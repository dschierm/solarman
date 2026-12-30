#include "solarman.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <arpa/inet.h>
#include <netinet/in.h>

// Solarman "V5" frame format (reverse engineered, see
// https://pysolarmanv5.readthedocs.io/en/stable/solarmanv5_protocol.html):
//
//  Header (11 bytes, little endian):
//    0xA5 | length(2) | control_code(2) | serial(2) | logger_serial(4)
//  Request payload (15 bytes + Modbus RTU frame):
//    frame_type(1)=0x02 | sensor_type(2)=0 | total_working(4)=0 |
//    power_on(4)=0 | offset(4)=0 | <Modbus RTU frame>
//  Trailer (2 bytes):
//    checksum(1) | 0x15
//
// Response payload is 14 bytes + Modbus RTU frame (one byte shorter: frame
// type + status instead of frame type + 2-byte sensor type), so the Modbus
// RTU frame starts at header(11) + 14 = offset 25 in the raw response.

namespace esphome {
namespace solarman {

static const char *const TAG = "solarman";
static const uint16_t RESPONSE_HEADER_LEN = 11;
static const uint16_t RESPONSE_PAYLOAD_FIXED_LEN = 14;  // frame_type+status+working+poweron+offset
static const uint16_t RESPONSE_MODBUS_OFFSET = RESPONSE_HEADER_LEN + RESPONSE_PAYLOAD_FIXED_LEN;  // 25
static const uint32_t CONNECT_TIMEOUT_MS = 3000;
static const uint32_t REPLY_TIMEOUT_MS = 5000;
static const uint16_t MAX_BLOCK_REGISTERS = 60;
static const uint32_t BLOCK_PAUSE_MS = 100;  // give the logger a breather between requests

// Formats a raw frame as "A5 10 00 ..." for the log. Local helper because
// ESPHome's own hex formatting functions differ between releases.
static std::string frame_to_hex(const uint8_t *data, size_t len) {
  static const char DIGITS[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(len * 3);
  for (size_t i = 0; i < len; i++) {
    if (i != 0)
      out += ' ';
    out += DIGITS[data[i] >> 4];
    out += DIGITS[data[i] & 0x0F];
  }
  return out;
}

void Solarman::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Solarman logger connection to %s:%u", this->ip_address_.c_str(), this->port_);
  this->build_blocks_();
  this->disable_loop();  // only needed while a request is running
}

void Solarman::build_blocks_() {
  std::sort(this->sensors_.begin(), this->sensors_.end(), [](const SolarmanSensor *a, const SolarmanSensor *b) {
    if (a->get_function_code() != b->get_function_code())
      return a->get_function_code() < b->get_function_code();
    return a->get_register() < b->get_register();
  });

  this->blocks_.clear();
  for (size_t i = 0; i < this->sensors_.size(); i++) {
    const auto *sensor = this->sensors_[i];
    const uint32_t start = sensor->get_register();
    const uint32_t end = start + sensor->get_register_count();  // exclusive
    if (!this->blocks_.empty()) {
      auto &block = this->blocks_.back();
      const uint32_t block_end = static_cast<uint32_t>(block.start) + block.count;
      const uint32_t new_end = std::max(block_end, end);
      if (block.function_code == sensor->get_function_code() && start <= block_end + this->max_register_gap_ &&
          new_end - block.start <= MAX_BLOCK_REGISTERS) {
        block.count = static_cast<uint16_t>(new_end - block.start);
        block.sensor_count++;
        continue;
      }
    }
    this->blocks_.push_back({sensor->get_function_code(), sensor->get_register(), sensor->get_register_count(), i, 1});
  }
}

void Solarman::dump_config() {
  ESP_LOGCONFIG(TAG, "Solarman:");
  ESP_LOGCONFIG(TAG, "  Logger IP: %s", this->ip_address_.c_str());
  ESP_LOGCONFIG(TAG, "  Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  Logger Serial: %u", (unsigned) this->serial_number_);
  ESP_LOGCONFIG(TAG, "  Modbus Address: %u", this->modbus_address_);
  ESP_LOGCONFIG(TAG, "  Registered sensors: %u", (unsigned) this->sensors_.size());
  for (const auto &block : this->blocks_) {
    ESP_LOGCONFIG(TAG, "  Read: function %u, registers %u-%u, %u sensors", block.function_code, block.start,
                  block.start + block.count - 1, (unsigned) block.sensor_count);
  }
}

uint16_t Solarman::modbus_crc16_(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t pos = 0; pos < len; pos++) {
    crc ^= static_cast<uint16_t>(data[pos]);
    for (uint8_t i = 0; i < 8; i++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

uint8_t Solarman::v5_checksum_(const uint8_t *data, uint16_t len) {
  uint16_t sum = 0;
  for (uint16_t i = 0; i < len; i++) {
    sum += data[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

// Builds a full Solarman V5 request frame (header + payload + trailer).
void Solarman::build_request_(uint8_t (&buf)[REQUEST_LEN], uint8_t slave, uint8_t function, uint16_t reg,
                              uint16_t count) {
  // Modbus RTU request frame: addr, function, reg_hi, reg_lo, count_hi, count_lo, crc_lo, crc_hi
  uint8_t modbus[8];
  modbus[0] = slave;
  modbus[1] = function;
  modbus[2] = static_cast<uint8_t>(reg >> 8);
  modbus[3] = static_cast<uint8_t>(reg & 0xFF);
  modbus[4] = static_cast<uint8_t>(count >> 8);
  modbus[5] = static_cast<uint8_t>(count & 0xFF);
  uint16_t crc = modbus_crc16_(modbus, 6);
  modbus[6] = static_cast<uint8_t>(crc & 0xFF);  // Modbus CRC is transmitted low byte first
  modbus[7] = static_cast<uint8_t>(crc >> 8);
  constexpr uint8_t modbus_len = sizeof(modbus);

  constexpr uint16_t payload_len = 15 + modbus_len;  // fixed request payload fields + Modbus frame
  uint16_t idx = 0;

  buf[idx++] = 0xA5;                                  // Start
  buf[idx++] = static_cast<uint8_t>(payload_len & 0xFF);  // Length (LE)
  buf[idx++] = static_cast<uint8_t>(payload_len >> 8);
  buf[idx++] = 0x10;                                  // Control code 0x4510 (LE bytes: 0x10, 0x45)
  buf[idx++] = 0x45;
  buf[idx++] = static_cast<uint8_t>(this->seq_ & 0xFF);   // Serial/sequence (LE)
  buf[idx++] = static_cast<uint8_t>(this->seq_ >> 8);
  buf[idx++] = static_cast<uint8_t>(this->serial_number_ & 0xFF);         // Logger serial (LE)
  buf[idx++] = static_cast<uint8_t>((this->serial_number_ >> 8) & 0xFF);
  buf[idx++] = static_cast<uint8_t>((this->serial_number_ >> 16) & 0xFF);
  buf[idx++] = static_cast<uint8_t>((this->serial_number_ >> 24) & 0xFF);

  buf[idx++] = 0x02;  // Frame type: solar inverter
  buf[idx++] = 0x00;  // Sensor type (LE, 2 bytes)
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;  // Total working time (4 bytes)
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;  // Power on time (4 bytes)
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;  // Offset time (4 bytes)
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;
  buf[idx++] = 0x00;

  memcpy(&buf[idx], modbus, modbus_len);
  idx += modbus_len;

  uint8_t checksum = v5_checksum_(&buf[1], idx - 1);  // everything after Start, before checksum/end
  buf[idx++] = checksum;
  buf[idx++] = 0x15;  // End

  static_assert(11 + payload_len + 2 == REQUEST_LEN, "request buffer does not match the frame");
  this->seq_++;
}

void Solarman::update() {
  if (this->ip_address_.empty() || this->serial_number_ == 0) {
    // Not configured yet (e.g. first boot before the user has set IP/serial
    // via the web UI) -- skip polling instead of spamming failed connects.
    return;
  }
  if (this->polling_ || this->blocks_.empty()) {
    return;  // previous round still running
  }
  this->polling_ = true;
  this->next_block_ = 0;
  this->start_block_();
}

// Reading a block never blocks: start_block_() begins connecting, loop() then
// advances through connecting, sending and receiving whenever there is
// something to do, and finish_block_() moves on to the next block.
void Solarman::start_block_() {
  this->state_start_ = millis();
  this->socket_ = socket::socket_loop_monitored(AF_INET, SOCK_STREAM, 0);
  if (!this->socket_ || this->socket_->setblocking(false) != 0) {
    ESP_LOGW(TAG, "Could not create socket");
    this->finish_block_(ReadResult::UNREACHABLE);
    return;
  }

  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(this->port_);
  addr.sin_addr.s_addr = inet_addr(this->ip_address_.c_str());
  if (this->socket_->connect(reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0 && errno != EINPROGRESS) {
    ESP_LOGW(TAG, "Could not connect to logger at %s:%u (error %d)", this->ip_address_.c_str(), this->port_, errno);
    this->finish_block_(ReadResult::UNREACHABLE);
    return;
  }
  this->state_ = State::CONNECTING;
  this->enable_loop();
}

void Solarman::loop() {
  switch (this->state_) {
    case State::IDLE:
      this->disable_loop();
      break;
    case State::CONNECTING:
      this->check_connected_();
      break;
    case State::RECEIVING:
      this->receive_();
      break;
  }
}

void Solarman::check_connected_() {
  int err = 0;
  switch (socket::poll_connect(*this->socket_, err)) {
    case socket::ConnectPollResult::CONNECT_POLL_RESULT_CONNECTED:
      this->send_request_();
      return;
    case socket::ConnectPollResult::CONNECT_POLL_RESULT_ERROR:
      ESP_LOGW(TAG, "Could not connect to logger at %s:%u (error %d)", this->ip_address_.c_str(), this->port_, err);
      this->finish_block_(ReadResult::UNREACHABLE);
      return;
    case socket::ConnectPollResult::CONNECT_POLL_RESULT_PENDING:
      break;
  }
  if (millis() - this->state_start_ >= CONNECT_TIMEOUT_MS) {
    ESP_LOGW(TAG, "Could not connect to logger at %s:%u (timeout)", this->ip_address_.c_str(), this->port_);
    this->finish_block_(ReadResult::UNREACHABLE);
  }
}

void Solarman::send_request_() {
  const RegisterBlock &block = this->blocks_[this->next_block_];
  // The logger echoes the low byte of our sequence number in its reply.
  this->sequence_ = static_cast<uint8_t>(this->seq_ & 0xFF);
  uint8_t request[REQUEST_LEN];
  this->build_request_(request, this->modbus_address_, block.function_code, block.start, block.count);
  // The send buffer of a fresh connection always has room for these few bytes.
  if (this->socket_->write(request, REQUEST_LEN) != static_cast<ssize_t>(REQUEST_LEN)) {
    ESP_LOGW(TAG, "Register 0x%04X: could not send request to logger", block.start);
    this->finish_block_(ReadResult::UNREACHABLE);
    return;
  }
  this->rx_len_ = 0;
  this->skip_bytes_ = 0;
  this->skipped_frames_ = 0;
  this->state_start_ = millis();
  this->state_ = State::RECEIVING;
}

// Takes whatever has arrived so far, without waiting for more.
//
// Some loggers send every reply to every connected client, so frames that
// answer somebody else's request (Home Assistant, another ESP, ...) can arrive
// before ours. Those are skipped. The header declares the exact payload
// length, so there is no need to guess where a frame ends.
void Solarman::receive_() {
  const uint16_t reg = this->blocks_[this->next_block_].start;
  uint8_t *rx = this->rx_buffer_;
  while (true) {
    const bool skipping = this->skip_bytes_ > 0;
    const size_t wanted = skipping ? std::min(this->skip_bytes_, sizeof(this->rx_buffer_))
                                   : (this->rx_len_ < RESPONSE_HEADER_LEN
                                          ? static_cast<size_t>(RESPONSE_HEADER_LEN)
                                          : static_cast<size_t>(RESPONSE_HEADER_LEN) + this->payload_len_ + 2) -
                                         this->rx_len_;
    const ssize_t r = this->socket_->read(skipping ? rx : rx + this->rx_len_, wanted);
    if (r == 0) {
      ESP_LOGW(TAG, "Register 0x%04X: logger closed the connection", reg);
      this->finish_block_(ReadResult::UNREACHABLE);
      return;
    }
    if (r < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK) {
        ESP_LOGW(TAG, "Register 0x%04X: connection to logger failed (error %d)", reg, errno);
        this->finish_block_(ReadResult::UNREACHABLE);
        return;
      }
      break;  // nothing more for now
    }
    if (skipping) {
      this->skip_bytes_ -= r;
      continue;
    }
    this->rx_len_ += r;
    if (static_cast<size_t>(r) < wanted)
      continue;

    if (this->rx_len_ > RESPONSE_HEADER_LEN) {  // header and payload complete
      ESP_LOGV(TAG, "Register 0x%04X: response %s", reg, frame_to_hex(rx, this->rx_len_).c_str());
      this->finish_block_(this->handle_response_());
      return;
    }

    // Header complete
    if (rx[0] != 0xA5) {
      ESP_LOGW(TAG, "Register 0x%04X: bad start byte 0x%02X", reg, rx[0]);
      this->finish_block_(ReadResult::UNREACHABLE);
      return;
    }
    this->payload_len_ = static_cast<uint16_t>(rx[1]) | (static_cast<uint16_t>(rx[2]) << 8);
    // A data response has control code 0x1510 (LE bytes 0x10, 0x15).
    if (rx[3] != 0x10 || rx[4] != 0x15 || rx[5] != this->sequence_) {
      ESP_LOGV(TAG, "Register 0x%04X: skipping frame for another client: %s", reg,
               frame_to_hex(rx, RESPONSE_HEADER_LEN).c_str());
      this->skip_bytes_ = static_cast<size_t>(this->payload_len_) + 2;  // payload + checksum + end
      this->rx_len_ = 0;
      this->skipped_frames_++;
      continue;
    }
    if (this->payload_len_ < RESPONSE_PAYLOAD_FIXED_LEN ||
        static_cast<size_t>(RESPONSE_HEADER_LEN) + this->payload_len_ + 2 > sizeof(this->rx_buffer_)) {
      ESP_LOGW(TAG, "Register 0x%04X: implausible response length %u, header: %s", reg, this->payload_len_,
               frame_to_hex(rx, RESPONSE_HEADER_LEN).c_str());
      this->finish_block_(ReadResult::UNREACHABLE);
      return;
    }
  }

  if (millis() - this->state_start_ >= REPLY_TIMEOUT_MS) {
    ESP_LOGW(TAG, "Register 0x%04X: no reply from logger (%u bytes, %u replies to other clients skipped)", reg,
             (unsigned) this->rx_len_, (unsigned) this->skipped_frames_);
    this->finish_block_(ReadResult::UNREACHABLE);
  }
}

void Solarman::finish_block_(ReadResult result) {
  if (this->socket_) {
    this->socket_->close();
    this->socket_.reset();
  }
  this->state_ = State::IDLE;
  this->next_block_++;
  if (result == ReadResult::UNREACHABLE || this->next_block_ >= this->blocks_.size()) {
    this->polling_ = false;
    return;
  }
  this->set_timeout("next_block", BLOCK_PAUSE_MS, [this]() { this->start_block_(); });
}

// Checks the complete frame in rx_buffer_ and publishes its values.
ReadResult Solarman::handle_response_() {
  const RegisterBlock &block = this->blocks_[this->next_block_];
  const uint16_t reg = block.start;
  const uint8_t *response = this->rx_buffer_;
  const size_t got = this->rx_len_;

  uint16_t modbus_len = this->payload_len_ - RESPONSE_PAYLOAD_FIXED_LEN;
  const uint8_t *modbus = &response[RESPONSE_MODBUS_OFFSET];
  // Smallest valid Modbus RTU reply is 5 bytes (addr, function, count/exception, crc x2).
  // Anything shorter is the logger itself refusing the request, with a status
  // code in place of the Modbus frame. The header of its reply carries the
  // logger's real serial, so a wrong configured serial (typically the
  // inverter's instead of the logger's; seen as code 0x06) can be named.
  if (modbus_len < 5) {
    uint32_t logger_serial = static_cast<uint32_t>(response[7]) | (static_cast<uint32_t>(response[8]) << 8) |
                             (static_cast<uint32_t>(response[9]) << 16) | (static_cast<uint32_t>(response[10]) << 24);
    if (logger_serial != this->serial_number_) {
      ESP_LOGW(TAG,
               "Register 0x%04X: wrong logger serial number: configured %u, but the logger reports %u. "
               "Use the logger's serial, not the inverter's",
               reg, (unsigned) this->serial_number_, (unsigned) logger_serial);
      return ReadResult::UNREACHABLE;
    } else {
      ESP_LOGW(TAG, "Register 0x%04X: logger returned error code 0x%02X instead of data: %s", reg,
               modbus_len > 0 ? modbus[0] : 0, frame_to_hex(response, got).c_str());
    }
    return ReadResult::FAILED;
  }

  uint8_t function = modbus[1];
  if (function & 0x80) {
    ESP_LOGW(TAG, "Register 0x%04X: Modbus exception 0x%02X", reg, modbus[2]);
    return ReadResult::FAILED;
  }
  if (modbus[0] != this->modbus_address_ || function != block.function_code) {
    ESP_LOGW(TAG, "Register 0x%04X: reply for addr %u fc %u, expected addr %u fc %u: %s", reg, modbus[0], function,
             this->modbus_address_, block.function_code, frame_to_hex(response, got).c_str());
    return ReadResult::FAILED;
  }
  uint8_t byte_count = modbus[2];
  if (byte_count != block.count * 2 || 3u + byte_count + 2u > modbus_len) {
    ESP_LOGW(TAG, "Register 0x%04X: unexpected Modbus payload (byte_count=%u, have %u): %s", reg, byte_count,
             modbus_len, frame_to_hex(response, got).c_str());
    return ReadResult::FAILED;
  }
  uint16_t crc = modbus_crc16_(modbus, 3 + byte_count);
  uint16_t rx_crc = static_cast<uint16_t>(modbus[3 + byte_count]) |
                    (static_cast<uint16_t>(modbus[4 + byte_count]) << 8);
  if (crc != rx_crc) {
    ESP_LOGW(TAG, "Register 0x%04X: Modbus CRC mismatch: %s", reg, frame_to_hex(response, got).c_str());
    return ReadResult::FAILED;
  }

  uint16_t values[MAX_BLOCK_REGISTERS];
  for (uint16_t i = 0; i < block.count; i++) {
    values[i] = static_cast<uint16_t>((modbus[3 + 2 * i] << 8) | modbus[4 + 2 * i]);
  }
  for (size_t i = 0; i < block.sensor_count; i++) {
    auto *sensor = this->sensors_[block.first_sensor + i];
    sensor->publish_registers(&values[sensor->get_register() - block.start]);
  }
  return ReadResult::OK;
}

}  // namespace solarman
}  // namespace esphome

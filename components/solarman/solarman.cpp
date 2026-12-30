#include "solarman.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <algorithm>
#include <cstring>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/time.h>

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
static const uint32_t IO_TIMEOUT_MS = 2000;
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

// Reads until exactly `len` bytes have been collected into `buf`, or
// `timeout_ms` has elapsed since `start_ms` (millis() at the start of the
// whole read_register_ call, shared across both header and body reads so
// one slow logger can't stack up multiple full timeouts). Uses subtraction
// for the elapsed check so it stays correct across millis() overflow.
// Returns the number of bytes actually collected (may be < len on timeout /
// short response / connection close).
static size_t read_until(socket::Socket *sock, uint8_t *buf, size_t len, uint32_t start_ms, uint32_t timeout_ms) {
  size_t got = 0;
  while (got < len) {
    const uint32_t elapsed = millis() - start_ms;
    if (elapsed >= timeout_ms)
      break;
    // Never block past the overall deadline, however many frames came before.
    const uint32_t left = timeout_ms - elapsed;
    struct timeval tv {};
    tv.tv_sec = left / 1000;
    tv.tv_usec = (left % 1000) * 1000;
    sock->setsockopt(SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ssize_t r = sock->read(buf + got, len - got);
    if (r > 0) {
      got += static_cast<size_t>(r);
    } else {
      // r == 0: connection closed by peer. r < 0: real error, or the
      // SO_RCVTIMEO timeout expired (EAGAIN/EWOULDBLOCK). Either way, stop.
      break;
    }
  }
  return got;
}

void Solarman::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Solarman logger connection to %s:%u", this->ip_address_.c_str(), this->port_);
  this->build_blocks_();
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

// Builds a full Solarman V5 request frame (header + payload + trailer) into
// `buf` (caller must provide at least 32 bytes) and returns its length.
uint16_t Solarman::build_request_(uint8_t *buf, uint8_t slave, uint8_t function, uint16_t reg, uint16_t count) {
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
  const uint8_t modbus_len = sizeof(modbus);

  const uint16_t payload_len = 15 + modbus_len;  // fixed request payload fields + Modbus frame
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

  this->seq_++;
  return idx;
}

ReadResult Solarman::read_block_(const RegisterBlock &block, uint16_t *out) {
  const uint16_t reg = block.start;
  // Uses ESPHome's portable socket wrapper (esphome/components/socket) instead
  // of Arduino's WiFiClient, so this works under both `framework: arduino` and
  // `framework: esp-idf`.
  auto sock = socket::socket(AF_INET, SOCK_STREAM, 0);
  if (!sock) {
    ESP_LOGW(TAG, "Could not create socket");
    return ReadResult::UNREACHABLE;
  }

  struct timeval tv {};
  tv.tv_sec = IO_TIMEOUT_MS / 1000;
  tv.tv_usec = (IO_TIMEOUT_MS % 1000) * 1000;
  sock->setsockopt(SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  sock->setsockopt(SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(this->port_);
  addr.sin_addr.s_addr = inet_addr(this->ip_address_.c_str());

  if (sock->connect(reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
    ESP_LOGW(TAG, "Could not connect to logger at %s:%u", this->ip_address_.c_str(), this->port_);
    return ReadResult::UNREACHABLE;
  }

  // The logger echoes the low byte of our sequence number in its reply.
  const uint8_t sequence = static_cast<uint8_t>(this->seq_ & 0xFF);
  uint8_t request[32];
  uint16_t req_len = this->build_request_(request, this->modbus_address_, block.function_code,
                                           reg, block.count);
  if (sock->write(request, req_len) != req_len) {
    ESP_LOGW(TAG, "Register 0x%04X: short write to logger", reg);
    sock->close();
    return ReadResult::UNREACHABLE;
  }

  // Some loggers send every reply to every connected client, so frames that
  // answer somebody else's request (Home Assistant, another ESP, ...) can
  // arrive before ours. Read frame by frame and skip those until ours arrives
  // or the time is up. The header declares the exact payload length, so there
  // is no need to guess where a frame ends.
  uint8_t response[200];
  const uint32_t start_ms = millis();
  uint16_t payload_len = 0;
  size_t got = 0;
  unsigned skipped = 0;
  while (true) {
    got = read_until(sock.get(), response, RESPONSE_HEADER_LEN, start_ms, IO_TIMEOUT_MS);
    if (got < RESPONSE_HEADER_LEN) {
      ESP_LOGW(TAG, "Register 0x%04X: no reply from logger (%u bytes, %u replies to other clients skipped)", reg,
               (unsigned) got, skipped);
      sock->close();
      return ReadResult::UNREACHABLE;
    }
    if (response[0] != 0xA5) {
      ESP_LOGW(TAG, "Register 0x%04X: bad start byte 0x%02X", reg, response[0]);
      sock->close();
      return ReadResult::UNREACHABLE;
    }

    payload_len = static_cast<uint16_t>(response[1]) | (static_cast<uint16_t>(response[2]) << 8);
    size_t rest_len = static_cast<size_t>(payload_len) + 2;  // payload + 2-byte trailer (checksum, end)

    // A data response has control code 0x1510 (LE bytes 0x10, 0x15).
    const bool ours = response[3] == 0x10 && response[4] == 0x15 && response[5] == sequence;
    if (!ours) {
      ESP_LOGV(TAG, "Register 0x%04X: skipping frame for another client: %s", reg,
               frame_to_hex(response, RESPONSE_HEADER_LEN).c_str());
      skipped++;
      bool complete = true;
      while (rest_len > 0 && complete) {
        const size_t chunk = std::min(rest_len, sizeof(response));
        complete = read_until(sock.get(), response, chunk, start_ms, IO_TIMEOUT_MS) == chunk;
        rest_len -= chunk;
      }
      continue;  // if it was cut short, the next header read reports it
    }

    if (payload_len < RESPONSE_PAYLOAD_FIXED_LEN || RESPONSE_HEADER_LEN + rest_len > sizeof(response)) {
      ESP_LOGW(TAG, "Register 0x%04X: implausible response length %u, header: %s", reg, payload_len,
               frame_to_hex(response, RESPONSE_HEADER_LEN).c_str());
      sock->close();
      return ReadResult::UNREACHABLE;
    }

    const size_t rest_got = read_until(sock.get(), response + RESPONSE_HEADER_LEN, rest_len, start_ms, IO_TIMEOUT_MS);
    got = RESPONSE_HEADER_LEN + rest_got;
    if (rest_got < rest_len) {
      ESP_LOGW(TAG, "Register 0x%04X: incomplete response (%u of %u bytes): %s", reg, (unsigned) got,
               (unsigned) (RESPONSE_HEADER_LEN + rest_len), frame_to_hex(response, got).c_str());
      sock->close();
      return ReadResult::UNREACHABLE;
    }
    break;
  }
  sock->close();
  ESP_LOGV(TAG, "Register 0x%04X: response %s", reg, frame_to_hex(response, got).c_str());

  uint16_t modbus_len = payload_len - RESPONSE_PAYLOAD_FIXED_LEN;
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

  for (uint16_t i = 0; i < block.count; i++) {
    out[i] = static_cast<uint16_t>((modbus[3 + 2 * i] << 8) | modbus[4 + 2 * i]);
  }
  return ReadResult::OK;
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
  this->read_next_block_();
}

// Reads one block, then returns to the main loop before the next one so that
// WiFi, the web server etc. get their turn in between.
void Solarman::read_next_block_() {
  const RegisterBlock &block = this->blocks_[this->next_block_++];
  uint16_t values[MAX_BLOCK_REGISTERS];
  const ReadResult result = this->read_block_(block, values);
  if (result == ReadResult::OK) {
    for (size_t i = 0; i < block.sensor_count; i++) {
      auto *sensor = this->sensors_[block.first_sensor + i];
      sensor->publish_registers(&values[sensor->get_register() - block.start]);
    }
  }
  if (result == ReadResult::UNREACHABLE || this->next_block_ >= this->blocks_.size()) {
    this->polling_ = false;
    return;
  }
  this->set_timeout("next_block", BLOCK_PAUSE_MS, [this]() { this->read_next_block_(); });
}

}  // namespace solarman
}  // namespace esphome

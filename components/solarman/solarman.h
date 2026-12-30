#pragma once

#include <memory>
#include <vector>
#include <string>
#include <cstdlib>
#include <cstring>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text/text.h"
#include "esphome/components/socket/socket.h"

namespace esphome {
namespace solarman {

// A single Modbus register exposed as an ESPHome sensor.
class SolarmanSensor : public sensor::Sensor {
 public:
  void set_register(uint16_t reg) { this->register_ = reg; }
  void set_register_count(uint8_t count) { this->register_count_ = count; }
  void set_function_code(uint8_t fc) { this->function_code_ = fc; }
  void set_low_word_first(bool low_first) { this->low_word_first_ = low_first; }
  void set_signed(bool s) { this->is_signed_ = s; }
  void set_scale(float scale) { this->scale_ = scale; }
  void set_offset(float offset) { this->offset_ = offset; }

  uint16_t get_register() const { return this->register_; }
  uint8_t get_register_count() const { return this->register_count_; }
  uint8_t get_function_code() const { return this->function_code_; }

  // Assemble this sensor's value from its registers and publish it.
  void publish_registers(const uint16_t *regs) {
    uint32_t raw = regs[0];
    if (this->register_count_ >= 2) {
      raw = this->low_word_first_ ? (static_cast<uint32_t>(regs[1]) << 16) | regs[0]
                                  : (static_cast<uint32_t>(regs[0]) << 16) | regs[1];
    }
    this->publish_raw(raw);
  }

  // Convert a raw (unsigned) register value into the final float and publish it.
  void publish_raw(uint32_t raw_value) {
    float value;
    if (this->is_signed_) {
      if (this->register_count_ >= 2) {
        value = static_cast<float>(static_cast<int32_t>(raw_value));
      } else {
        value = static_cast<float>(static_cast<int16_t>(raw_value));
      }
    } else {
      value = static_cast<float>(raw_value);
    }
    value = value * this->scale_ + this->offset_;
    this->publish_state(value);
  }

 protected:
  uint16_t register_{0};
  uint8_t register_count_{1};
  uint8_t function_code_{4};
  bool low_word_first_{false};
  bool is_signed_{false};
  float scale_{1.0f};
  float offset_{0.0f};
};

// A run of nearby registers fetched with a single Modbus request, and the
// slice of the (sorted) sensor list that it serves.
struct RegisterBlock {
  uint8_t function_code;
  uint16_t start;
  uint16_t count;
  size_t first_sensor;
  size_t sensor_count;
};

enum class ReadResult : uint8_t {
  OK,
  FAILED,       // this block failed, others may still work
  UNREACHABLE,  // logger not reachable or refusing us: pointless to go on
};

// The hub: talks to the Solarman dongle and polls all registered
// SolarmanSensor children once per update_interval, one block at a time.
class Solarman : public PollingComponent {
 public:
  // These are also called at runtime by the optional SolarmanIpText /
  // SolarmanSerialText entities below when the user edits them from the
  // ESP's own web UI.
  void set_ip_address(const std::string &ip) { this->ip_address_ = ip; }
  void set_port(uint16_t port) { this->port_ = port; }
  void set_serial_number(uint32_t serial) { this->serial_number_ = serial; }
  void set_modbus_address(uint8_t addr) { this->modbus_address_ = addr; }
  void set_max_register_gap(uint8_t gap) { this->max_register_gap_ = gap; }
  void register_sensor(SolarmanSensor *sensor) { this->sensors_.push_back(sensor); }

  const std::string &get_ip_address() const { return this->ip_address_; }
  uint32_t get_serial_number() const { return this->serial_number_; }

  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

 protected:
  enum class State : uint8_t { IDLE, CONNECTING, RECEIVING };

  void build_blocks_();
  void start_block_();
  void check_connected_();
  void send_request_();
  void receive_();
  ReadResult handle_response_();
  void finish_block_(ReadResult result);
  // Header (11) + fixed payload fields (15) + Modbus RTU frame (8) + trailer (2)
  static constexpr size_t REQUEST_LEN = 11 + 15 + 8 + 2;
  // Fills the whole buffer; taking it by reference makes the compiler check its size.
  void build_request_(uint8_t (&buf)[REQUEST_LEN], uint8_t slave, uint8_t function, uint16_t reg, uint16_t count);
  static uint16_t modbus_crc16_(const uint8_t *data, uint16_t len);
  static uint8_t v5_checksum_(const uint8_t *data, uint16_t len);

  std::string ip_address_;
  uint16_t port_{8899};
  uint32_t serial_number_{0};
  uint8_t modbus_address_{1};
  uint8_t max_register_gap_{16};
  uint16_t seq_{0x0001};
  std::vector<SolarmanSensor *> sensors_;
  std::vector<RegisterBlock> blocks_;
  size_t next_block_{0};
  bool polling_{false};

  // The request currently running
  State state_{State::IDLE};
  std::unique_ptr<socket::Socket> socket_;
  uint32_t state_start_{0};
  uint8_t sequence_{0};
  uint8_t rx_buffer_[200];
  size_t rx_len_{0};
  uint16_t payload_len_{0};
  size_t skip_bytes_{0};
  uint16_t skipped_frames_{0};
};

// Fixed-size, trivially-copyable storage for the IP string flash preference.
struct SolarmanIpStorage {
  char ip[16] = {0};
};

/// Editable "Logger IP Address" text field, shown in ESPHome's built-in web
/// server (web_server component). Persists to flash so it survives reboots
/// without Home Assistant or a recompile.
class SolarmanIpText : public text::Text, public Component {
 public:
  void set_parent(Solarman *parent) { this->parent_ = parent; }

  void setup() override {
    this->pref_ = global_preferences->make_preference<SolarmanIpStorage>(0x536F6C01);
    SolarmanIpStorage stored{};
    if (this->pref_.load(&stored) && stored.ip[0] != '\0') {
      this->parent_->set_ip_address(std::string(stored.ip));
    }
    this->publish_state(this->parent_->get_ip_address());
  }

  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  void control(const std::string &value) override {
    this->parent_->set_ip_address(value);

    SolarmanIpStorage s{};
    strncpy(s.ip, value.c_str(), sizeof(s.ip) - 1);
    this->pref_.save(&s);

    this->publish_state(value);
  }

  Solarman *parent_{nullptr};
  ESPPreferenceObject pref_;
};

/// Editable "Logger Serial Number" text field. Deliberately implemented as
/// `text`, not `number`: ESPHome's number entity stores its value as a
/// 32-bit float, which cannot exactly represent a full uint32 serial number
/// and would silently corrupt it. Persists to flash so it survives reboots
/// without Home Assistant or a recompile.
class SolarmanSerialText : public text::Text, public Component {
 public:
  void set_parent(Solarman *parent) { this->parent_ = parent; }

  void setup() override {
    this->pref_ = global_preferences->make_preference<uint32_t>(0x536F6C02);
    uint32_t stored = 0;
    if (this->pref_.load(&stored) && stored != 0) {
      this->parent_->set_serial_number(stored);
    }
    this->publish_state(std::to_string(this->parent_->get_serial_number()));
  }

  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  void control(const std::string &value) override {
    uint32_t parsed = static_cast<uint32_t>(strtoul(value.c_str(), nullptr, 10));
    this->parent_->set_serial_number(parsed);
    this->pref_.save(&parsed);
    this->publish_state(std::to_string(parsed));
  }

  Solarman *parent_{nullptr};
  ESPPreferenceObject pref_;
};

}  // namespace solarman
}  // namespace esphome

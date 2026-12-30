# solarman (ESPHome external component)

Connects an ESP32 directly to a Solarman/IGEN WiFi data logger dongle over
the local network (TCP port 8899) and reads Modbus registers from the
inverter using the proprietary "Solarman V5" frame format. No Solarman
Cloud, and no Home Assistant required — the dongle's IP address and serial
number can be set at runtime from the ESP's own `web_server` UI.

## Usage

```yaml
external_components:
  - source: github://dschierm/solarman@main
    components: [solarman]

web_server:
  version: 3

solarman:
  id: my_logger
  port: 8899
  modbus_address: 1
  update_interval: 15s

text:
  - platform: solarman
    solarman_id: my_logger
    type: ip_address
    name: "Logger IP Address"

  - platform: solarman
    solarman_id: my_logger
    type: serial_number
    name: "Logger Serial Number"

sensor:
  - platform: solarman
    solarman_id: my_logger
    name: "Battery SOC"
    register: 588
    function_code: 3
    unit_of_measurement: "%"
```

See `example.yaml` for a fuller example. Works with both `framework: type: arduino`
and `framework: type: esp-idf` (uses ESPHome's portable socket API, not
framework-specific networking).

Set the logger's IP and serial number from `http://<device-ip>/` after first
boot — no recompile needed, values persist to flash.

## Ready-made sensors: Deye SG0xLP3 three-phase hybrid

Instead of writing the sensors yourself, load the package with battery, solar,
grid, load, generator and energy sensors:

```yaml
packages:
  deye:
    url: https://github.com/dschierm/solarman
    ref: main
    files: [packages/deye_sg0xlp3.yaml]
    refresh: 0s
```

| Inverter | File |
|---|---|
| SUN-16K-SG05LP3-EU-SM2 | `packages/deye_sun-16k-sg05lp3-eu-sm2.yaml` |
| Other SG0xLP3 three-phase models | `packages/deye_sg0xlp3.yaml` |

Load only one of them; the 16K file already includes the shared one.

## Sensor options

| Option | Default | Meaning |
|---|---|---|
| `register` | required | First register |
| `register_count` | `1` | `2` for 32-bit values |
| `word_order` | `high_first` | `low_first` if the low half of a 32-bit value comes first (Deye) |
| `function_code` | `4` | `3` = holding, `4` = input registers |
| `signed` | `false` | Value can be negative |
| `scale`, `offset` | `1`, `0` | Published value = raw * scale + offset |

Registers up to 16 apart are fetched together (at most 60 per request), so
many sensors cost only a few requests per update. Set `max_register_gap` in the
`solarman:` block to change the 16, e.g. so that values which belong together
are always read at the same moment.

Other programs may read the same logger at the same time. Some loggers send
every reply to all connected clients; replies meant for others are skipped.

Reading does not block the ESP while it waits for the logger. Needs a current
ESPHome release (tested with 2026.12.3).

## Protocol notes

Frame format reverse-engineered / documented at
https://pysolarmanv5.readthedocs.io/en/stable/solarmanv5_protocol.html.
Modbus register maps vary by inverter model/firmware — verify against your
own inverter before trusting the example registers.

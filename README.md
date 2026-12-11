# Smart Med Dispenser

An elder-care medication dispenser built on **ESP32 + Zephyr RTOS**. A carousel of
medication slots is driven by a step/dir stepper, secured by a 12 V MOSFET solenoid
lock, and gated by RFID or fingerprint authentication. An INA219 power guard watches
the 12 V rail and forces a fail-safe unlock (anti-lockout) on brownout or over-current.
A Wi-Fi/MQTT client reports telemetry and drives a Tasmota smart plug.

## Features

- **Finite state machine** (`HOMING → IDLE_LOCKED → AUTH_WAIT → DISPENSING →
  UNLOCKED_READY → POWER_SAFE_UNLOCK / FAULT`) driven by a Zephyr **zbus** event bus.
- **Stepper glide** using the Zephyr `stepper_ctrl` step/dir API, with homing switch
  and configurable steps per slot.
- **Solenoid lock** on a MOSFET-driven 12 V rail with thermal cutoff (max on-time)
  and auto-relock idle timeout.
- **Dual authentication**: MFRC522 RFID over SPI and AS608/R307 fingerprint over UART.
- **INA219 power guard**: 3-sample debounced brownout/over-current detection, with
  fail-safe emergency unlock when the actuator cannot be trusted.
- **MQTT smart-plug automation**: JSON telemetry, remote commands, Tasmota plug
  control for charger scheduling.
- **Zephyr shell** commands for diagnostics and fault injection (`med status`, `med home`,
  `med dose`, power/auth simulation).
- **Simulation mode** (`CONFIG_MED_SIM_MOCK_PERIPHERALS`) mocks I2C/SPI/UART/stepper/lock
  so the firmware and FSM run on `native_sim` or `esp32sim` without hardware.
- **ztest unit tests** for the power guard and FSM (dispense + anti-lockout).

## Hardware

| Block | Part / Interface |
| --- | --- |
| MCU | ESP32 DevKitC (`esp32_devkitc/esp32/procpu`) |
| Carousel | Step/dir stepper driver (STEP GPIO25, DIR GPIO26, EN GPIO27) |
| Home sensor | GPIO1.2 with pull-up |
| Lock | 12 V solenoid via MOSFET (GPIO1.0) + door reed (GPIO1.3) |
| RFID | MFRC522 on SPI3 (CS GPIO0.5) |
| Biometric | AS608 / R307 fingerprint on UART2 @ 57600 |
| Power sense | INA219 on I2C0 @ 0x40 (100 mΩ shunt, 32 V FSR) |
| Alerts | Buzzer (GPIO1.1), RFID reset (GPIO0.4) |

Pin mapping lives in [`boards/esp32_devkitc_procpu.overlay`](boards/esp32_devkitc_procpu.overlay).

## Repository layout

```
.
├── CMakeLists.txt              # Zephyr application build
├── Kconfig                     # Tunables (slots, timing, thresholds, Wi-Fi/MQTT)
├── prj.conf                    # Hardware/default configuration
├── sim.conf                    # Simulation overlay (mocked peripherals, no networking)
├── boards/
│   └── esp32_devkitc_procpu.overlay
├── include/                    # Public headers (events, FSM, drivers, MQTT)
├── src/                        # Application + driver implementation
└── tests/                      # ztest suite for native_sim
```

## Build & flash (hardware)

Requires a Zephyr workspace with the ESP32 HAL (`west`). From the application root:

```sh
west build -b esp32_devkitc/esp32/procpu -d build-esp32 .
west flash -d build-esp32
```

## Build & run in simulation

`sim.conf` disables networking and mocks all physical peripherals, so the firmware can
run without a board (works with `esp32sim`):

```sh
west build -b esp32_devkitc/esp32/procpu -d build-esp32-sim \
    -- -DEXTRA_CONF_FILE=sim.conf
```

## Tests

```sh
west build -b native_sim/native/64 -d build-test -s tests
west build -d build-test -t run
```

or with Twister:

```sh
west twister -T tests -p native_sim
```

## Configuration

Key `Kconfig` options (defaults shown):

| Option | Default | Purpose |
| --- | --- | --- |
| `MED_NUM_SLOTS` | 7 | Carousel slots |
| `MED_STEPS_PER_SLOT` | 400 | Microsteps per slot |
| `MED_STEP_INTERVAL_US` | 1500 | Step pacing |
| `MED_SOLENOID_MAX_ON_MS` | 5000 | Thermal cutoff for lock |
| `MED_UNLOCK_IDLE_TIMEOUT_MS` | 30000 | Auto-relock after dispense |
| `MED_BROWNOUT_MV` | 10500 | Anti-lockout brownout threshold |
| `MED_OVERCURRENT_MA` | 1800 | Over-current threshold |
| `MED_POWER_POLL_MS` | 200 | INA219 poll interval |

> Change `MED_WIFI_SSID`, `MED_WIFI_PSK`, and `MED_MQTT_BROKER_ADDR` before deploying.

## License

Apache-2.0 (see SPDX headers in each source file).

# Smart Med Dispenser

An elder-care medication dispenser built on **ESP32 + Zephyr RTOS**. A carousel of
medication slots is driven by a step/dir stepper, secured by a 12 V MOSFET solenoid
lock, and gated by RFID or fingerprint authentication. An INA219 power guard watches
the 12 V rail and forces a fail-safe unlock (anti-lockout) on brownout or over-current.
A Wi-Fi/MQTT client reports telemetry and drives a Tasmota smart plug.

## Features

- **Finite state machine** (`HOMING → IDLE_LOCKED → AUTH_WAIT → DISPENSING →
  UNLOCKED_READY → POWER_SAFE_UNLOCK / FAULT`) driven by a Zephyr **zbus** event bus.
  The FSM uses a **message subscriber**, so every event is queued instead of being
  merged into the latest channel value.
- **Stepper glide** using the Zephyr `stepper_ctrl` step/dir API, with homing switch
  and configurable steps per slot. Homing checks the switch every
  `MED_HOME_CHUNK_STEPS` instead of every 10 steps.
- **Solenoid lock** on a MOSFET-driven 12 V rail with thermal cutoff (max on-time)
  and auto-relock idle timeout. The lock state follows the pulse cutoff, and the FSM
  returns to `IDLE_LOCKED` if the door is not opened in time.
- **Dual authentication**: MFRC522 RFID over SPI and AS608/R307 fingerprint over UART.
  Authorization is only accepted while a dose request is pending (`AUTH_WAIT`).
- **INA219 power guard**: 3-sample debounced brownout/over-current detection, a
  synchronous first sample at boot, and an explicit `UNKNOWN` state so a missing
  sensor can never leave the lock enabled.
- **MQTT smart-plug automation**: JSON telemetry, validated command payloads,
  QoS 1 acknowledgements, power-fault alerts, optional broker credentials, and
  Tasmota plug control. **Remote unlock is disabled by default.**
- **Zephyr shell** commands for diagnostics (`med status`, `med home`, `med dose`,
  `med unlock`, `med relock`) with strict slot/argument validation. Simulation
  injection commands are compiled out unless `MED_SHELL_SIM_COMMANDS` is enabled.
- **Simulation mode** (`CONFIG_MED_SIM_MOCK_PERIPHERALS`) mocks I2C/SPI/UART/stepper/lock
  so the firmware and FSM run on `native_sim` or `esp32sim` without hardware.
- **ztest unit tests** covering the power guard, FSM dispense/anti-lockout, auth
  gating, unlock-window expiry, power-safe recovery, and MQTT command parsing.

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
├── west.yml                    # Manifest (pins Zephyr v4.5.0)
├── prj.conf                    # Hardware/default configuration
├── sim.conf                    # Simulation overlay (mocked peripherals, no networking)
├── boards/
│   └── esp32_devkitc_procpu.overlay
├── include/                    # Public headers (events, FSM, drivers, MQTT)
├── src/                        # Application + driver implementation
├── tests/                      # ztest suite for native_sim
├── .github/workflows/ci.yml    # Twister CI on native_sim
└── LICENSE                     # Apache-2.0
```

## Build & flash (hardware)

Requires a Zephyr workspace with the ESP32 HAL (`west`). If the workspace does not
exist yet, `west.yml` pins Zephyr v4.5.0, so:

```sh
west init -l . && west update
```

The ESP32 Wi-Fi/PHY binaries are not in git; fetch them once before building the
production image:

```sh
west blobs fetch hal_espressif
west build -b esp32_devkitc/esp32/procpu -d build-esp32 .
west flash -d build-esp32
```

> Earlier revisions set `CONFIG_BUILD_ONLY_NO_BLOBS=y`, which produces a
> **non-functional** image. That option has been removed from `prj.conf`; the
> production build now links the real Wi-Fi blobs.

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
| `MED_HOME_CHUNK_STEPS` | 100 | Steps per homing switch check |
| `MED_SMART_PLUG_TOPIC` | `cmnd/smartplug/POWER` | Tasmota plug command topic |
| `MED_MQTT_USERNAME` / `MED_MQTT_PASSWORD` | empty | Optional broker credentials |
| `MED_ALLOW_REMOTE_UNLOCK` | `n` | Allow unlock via MQTT |
| `MED_SHELL_SIM_COMMANDS` | `y` only with sim | Expose power/auth injection commands |

## Security notes

- Remote unlock over MQTT is **off** unless `CONFIG_MED_ALLOW_REMOTE_UNLOCK=y`.
- MQTT commands accept only the exact tokens `home`, `relock`, `dose`, `unlock`
  or a flat JSON object such as `{"cmd":"dose","slot":3}`.
- Set `CONFIG_MED_MQTT_USERNAME` / `CONFIG_MED_MQTT_PASSWORD` and run the broker
  behind TLS before enabling any remote control. The bundled transport is plain
  MQTT (`MQTT_TRANSPORT_NON_SECURE`).
- Simulation commands (`med power`, `med rfid`, `med bio`) are disabled on
  production builds, so a serial console cannot forge an authorized scan.

> Change `MED_WIFI_SSID`, `MED_WIFI_PSK`, and `MED_MQTT_BROKER_ADDR` before deploying.

## License

Apache-2.0 — see [`LICENSE`](LICENSE) and the SPDX headers in each source file.

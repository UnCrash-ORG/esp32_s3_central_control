# Robot Central Controller

English | [简体中文](README_zh.md)

An ESP32-S3 central controller (firmware, hardware design, and wireless tuning console) developed for a robotics
competition. Built on **ESP-IDF** via **PlatformIO**, the system integrates closed-loop Mecanum drive control, 6-DOF
inertial attitude estimation, stepper and servo actuation, CRC-32 binary serial communication with a companion computer,
and a Wi-Fi SoftAP telemetry/OTA tuning interface.

> **Status:** Active development. Core firmware modules, hardware schematics/PCB, and the wireless tuning console are
> implemented; physical chassis geometry calibration, PID tuning, and full hardware-in-the-loop integration testing are
> still in progress.

---

## Table of Contents

- [Chip Selection](#chip-selection)
- [Peripheral Selection](#peripheral-selection)
- [Project Architecture](#project-architecture)
- [Module Division](#module-division)
- [Expected Implementation & Roadmap](#expected-implementation--roadmap)
- [Build, Flash & Usage](#build-flash--usage)
- [Continuous Integration](#continuous-integration)

---

## Chip Selection

Hardware design files are located in [`lceda/`](lceda/).

| Category                  | Part / Model                                        | Role & Selection Rationale                                                                                                                                                                                                                                                                                                             |
|---------------------------|-----------------------------------------------------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| **Main MCU**              | **ESP32-S3-WROOM-1 / 1U-N4** (`esp32-s3-devkitc-1`) | Dual-core Xtensa LX7 (up to 240 MHz) with 4 MB Flash and integrated 2.4 GHz Wi-Fi. Provides ample GPIOs and dedicated hardware peripherals (2× MCPWM groups, 4× PCNT units, RMT, LEDC, I2C, UART, 12-bit SAR ADC) to run deterministic 100 Hz motor control on Core 0 while offloading communication and wireless telemetry to Core 1. |
| **DC-DC Buck Converters** | **2× SCT2432STER**                                  | Synchronous step-down converters stepping battery voltage (`BAT`) down to regulated `+5V` rails to supply high-current actuators (servos) and logic circuitry.                                                                                                                                                                         |
| **3.3 V LDO Regulator**   | **ME6211C33M5G-N**                                  | Low-dropout linear regulator providing a clean 3.3 V rail for the ESP32-S3 and 3.3 V sensors.                                                                                                                                                                                                                                          |
| **Stepper Motor Drivers** | **2× A4988**                                        | Microstepping bipolar stepper driver modules controlled via `STEP`, `DIR`, and `EN` signals.                                                                                                                                                                                                                                           |
| **Input Protection**      | **SMBJ18A**                                         | TVS diode on the `XT60PW-M` main battery input for transient over-voltage protection.                                                                                                                                                                                                                                                  |

---

## Peripheral Selection

Complete pin assignments are defined in [`main/include/pin_config.h`](main/include/pin_config.h).

| Subsystem                        | Peripheral / Device                                                  | MCU Interface                                      | Key Configuration                                                                                                                |
|----------------------------------|----------------------------------------------------------------------|----------------------------------------------------|----------------------------------------------------------------------------------------------------------------------------------|
| **Chassis Drive**                | 4× Brushed DC (BDC) Motors with Quadrature Encoders (Mecanum layout) | **MCPWM** (Groups 0 & 1) + **PCNT** (4 units)      | 200 kHz PWM (10 MHz timer resolution); 1540 encoder ticks/rev; 1000 ns PCNT glitch filter.                                       |
| **Linear / Auxiliary Actuation** | 2× Stepper Motors (via A4988)                                        | **RMT** (`STEP` / `DIR` / `EN`)                    | Hardware pulse generation via `FastAccelStepper` with auto-enable.                                                               |
| **End-Effector Actuation**       | 4× PWM Servos                                                        | **LEDC** (Low-Speed Mode, Timer 0, Ch 0–3)         | Standard RC PWM servo control via `espressif/servo`.                                                                             |
| **Inertial Sensing (IMU)**       | **GY-521 (MPU6050)** 6-axis Accel + Gyro                             | **I2C** (`GPIO40` SDA, `GPIO41` SCL, `GPIO39` INT) | 400 kHz Fast Mode I2C; hardware mounting rotation transform, deadzone filtering, acceleration gating, and Mahony AHRS fusion.    |
| **Companion Computer Link**      | Host Serial Interface                                                | **UART0** (`GPIO43` TX, `GPIO44` RX)               | 115200 baud, 8N1; custom binary framed protocol (`0xAA 0x55` header + CRC-32).                                                   |
| **Battery Monitoring**           | Resistive Voltage Divider (56.2 kΩ / 10 kΩ, ratio `6.62`)            | **ADC1_CH5** (12 dB attenuation)                   | Curve-fitting calibrated oneshot ADC, 16-sample averaging at 1 Hz.                                                               |
| **Wireless Tuning & OTA**        | On-chip 2.4 GHz Wi-Fi                                                | **SoftAP** (`192.168.4.1`)                         | 20 MHz bandwidth, modem sleep disabled (`WIFI_PS_NONE`) for low-latency WebSocket telemetry, REST API tuning, and dual-slot OTA. |
| **USB Interface**                | USB Type-C & USB-A                                                   | **USB** (`GPIO19` D-, `GPIO20` D+)                 | Flashing, debugging, and peripheral power/connectivity.                                                                          |

---

## Project Architecture

### Dual-Core FreeRTOS Task Design

The firmware isolates time-critical motion control from I/O and networking by pinning tasks across the ESP32-S3's two
cores:

```mermaid
flowchart LR
    subgraph Core0["Core 0 — Real-Time Control"]
        CTRL["ControllerTask (100 Hz)<br/>Priority: MAX-1 | Stack: 8 KB<br/>IMU -> Yaw PID -> Mecanum IK -> 4x BDC PID"]
    end

    subgraph Shared["Shared State & Persistence"]
        MEM["sharing_contents<br/>(std::mutex + std::atomic)"]
        NVS["NVS Flash (pid_storage)<br/>Motor/Yaw PIDs & IMU Rotation"]
    end

    subgraph Core1["Core 1 — Communication & System"]
        UART["UARTTask (Event-Driven)<br/>Priority: MAX-1 | Stack: 8 KB<br/>Binary CRC-32 Host Protocol"]
        BAT["BATTask (1 Hz)<br/>Priority: MAX-2 | Stack: 4 KB<br/>Calibrated Battery ADC"]
        WEB["WebAPITask + httpd<br/>Priority: 5 | Stack: 8 KB<br/>REST API, 10-50 Hz Binary WS, OTA"]
    end

    UART <--> MEM
    WEB <--> MEM
    BAT --> MEM
    CTRL <--> MEM
    WEB <--> NVS
    CTRL -.->|Boot load| NVS
```

### Control & Data Flow

1. **Bootstrap (`app_main`)**: Initializes NVS (`pid_storage`), loads persisted PID configurations and IMU mounting
   rotation angle, instantiates all hardware drivers (MPU6050, 4× BDC motors, 4× servos, 2× steppers), and spawns the
   FreeRTOS tasks.
2. **Closed-Loop Motion Control (`ControllerTask`, 100 Hz)**:
    - Reads fused attitude (`yaw`, `pitch`, `roll`) from the GY-521 component.
    - Runs an outer-loop **Yaw PID** controller to compute angular velocity (`omega`) from the wrapped heading error.
    - Solves **Mecanum inverse kinematics** (`vx`, `vy`, `omega` → 4 wheel target velocities in RPS).
    - Executes 4 independent inner-loop **BDC velocity PID** controllers with pitch-based gravity feedforward (`kg`).
    - Supports safe pause/resume via `controller_mutex` (automatically stopping motors and preventing catch-up spikes on
      resume).
3. **Host Communication (`UARTTask`)**: Uses an interrupt-driven UART event queue to parse `0xAA 0x55`-delimited packets
   verified by `esp_crc32_le`. Supports IMU data queries (`ACQUIRE_IMU`), chassis velocity targets
   (`ACQUIRE_SET_SPEED`), servo angles (`ACQUIRE_SET_SERVO`), and stepper speed/relative/absolute motion
   (`ACQUIRE_SET_STEPPER_*`).
4. **Wireless Telemetry, Tuning & OTA (`WebAPITask` + `web/`)**:
    - Broadcasts a 2.4 GHz SoftAP (`Robot`, gateway `192.168.4.1`).
    - Streams compact 64-byte little-endian binary telemetry frames over WebSocket (`/ws`) at configurable `10–50 Hz`.
    - Exposes REST endpoints (`/api/pid`, `/api/control/*`, `/api/imu/*`, `/api/info`, `/api/ota`) for live PID
      hot-reloading, NVS persistence, non-blocking IMU calibration, and OTA firmware updates with automatic rollback
      protection.

### Flash Partition Layout (`4 MB`)

Defined in [`partitions.csv`](partitions.csv):

| Partition | Type / Subtype    | Offset     | Size    | Purpose                                                |
|-----------|-------------------|------------|---------|--------------------------------------------------------|
| `nvs`     | `data` / `nvs`    | `0x9000`   | 20 KB   | Persistent PID gains, IMU mounting angle, Wi-Fi config |
| `otadata` | `data` / `ota`    | `0xE000`   | 8 KB    | Active OTA slot selection & rollback state             |
| `ota_0`   | `app` / `ota_0`   | `0x10000`  | 1856 KB | Primary firmware slot                                  |
| `ota_1`   | `app` / `ota_1`   | `0x1E0000` | 1856 KB | Secondary OTA firmware slot                            |
| `storage` | `data` / `spiffs` | `0x3B0000` | 320 KB  | LittleFS / filesystem storage partition                |

---

## Module Division

```text
.
├── .github/workflows/             # GitHub Actions CI (cppcheck static analysis & firmware build)
├── lceda/                         # EasyEDA Pro (.eprj3) schematics, PCB, and panel files
│   └── sch/Central_Controller/    # Main.esch2 (MCU, drivers, I/O) & Power.esch2 (DC-DC rails)
├── main/
│   ├── components/                # Reusable firmware components
│   │   ├── bdc_motor_pid/         # MCPWM + PCNT closed-loop BDC motor velocity controller
│   │   ├── gy521/                 # MPU6050 driver, calibration, rotation transform & AHRS wrapper
│   │   ├── Mecanum/               # 4-wheel Mecanum inverse kinematics solver
│   │   └── MahonyAHRS/            # [Third-Party Open-Source] Mahony AHRS attitude filter
│   ├── include/
│   │   ├── pin_config.h           # Hardware GPIO & ADC channel definitions
│   │   ├── my_tasks.h             # FreeRTOS task priorities, stacks & shared state structs
│   │   ├── pid_storage.h          # NVS persistence interface for PID & IMU parameters
│   │   └── uart.h                 # Binary UART packet definitions & static layout assertions
│   ├── src/
│   │   ├── main.cpp               # Entry point, hardware init, task creation
│   │   ├── controller.cpp         # 100 Hz Mecanum + Yaw + BDC closed-loop control task
│   │   ├── uart.cpp               # Event-driven binary UART parser & command dispatcher
│   │   ├── bat_adc.cpp            # Calibrated battery voltage sampling task
│   │   ├── pid_storage.cpp        # NVS read/write/default initialization logic
│   │   ├── web_api.cpp            # SoftAP initialization & HTTP/WS server lifecycle
│   │   └── web_api/               # Modular Web API (common, http, json, ota, ws)
│   ├── CMakeLists.txt             # ESP-IDF component registration
│   └── idf_component.yml          # Managed ESP-IDF component dependencies
├── web/                           # Zero-dependency Node.js remote tuning & telemetry console
├── test/                          # PlatformIO test directory
├── partitions.csv                 # 4 MB dual-OTA flash partition table
└── platformio.ini                 # PlatformIO build & cppcheck configuration
```

### Third-Party & Open-Source Components

- **`main/components/MahonyAHRS`** *(Open-Source Third-Party Library)*: Based
  on [PaulStoffregen/MahonyAHRS](https://github.com/PaulStoffregen/MahonyAHRS) (Madgwick's implementation of Mahony's
  AHRS algorithm), extended with dynamic `dt` support for variable-interval updates. Excluded from project `cppcheck`
  rules in `platformio.ini`.
- **ESP-IDF Managed Components** ([`main/idf_component.yml`](main/idf_component.yml)):
    - `espressif/bdc_motor` — MCPWM brushed DC motor driver
    - `espp/pid` — PID controller library
    - `gin66/fastaccelstepper` — RMT-based accelerated stepper motor driver
    - `tny-robotics/mpu6050-esp-idf` — MPU6050 I2C driver
    - `espressif/servo` — LEDC PWM servo driver
    - `espressif/cjson` — JSON serialization for REST API endpoints

---

## Expected Implementation & Roadmap

### Implemented

- [x] Custom central controller schematics and PCB layout in EasyEDA Pro (`lceda/`).
- [x] Dual-core FreeRTOS task architecture (`ControllerTask`, `UARTTask`, `BATTask`, `WebAPITask`).
- [x] Closed-loop 4× BDC motor velocity control (MCPWM + quadrature PCNT + PID) and Mecanum inverse kinematics.
- [x] GY-521 (MPU6050) acquisition with mounting-angle rotation, deadzone/accel gating, non-blocking 300-sample
  calibration, and Mahony AHRS attitude fusion.
- [x] Stepper motor (A4988 via RMT) and 4× servo (LEDC) actuation.
- [x] CRC-32 binary UART protocol for companion computer control and IMU feedback.
- [x] Calibrated battery voltage monitoring via ADC.
- [x] NVS persistence for PID gains and IMU rotation angle.
- [x] Wi-Fi SoftAP REST API, 10–50 Hz binary WebSocket telemetry, dual-slot OTA updates, and standalone Web tuning
  console (`web/`).

### Pending / Planned

- [ ] **Physical Chassis Calibration**: Measure actual wheelbase/track width (`W`, `H` in [
  `main/src/controller.cpp`](main/src/controller.cpp)) and verify wheel diameter and encoder ticks per revolution on the
  assembled robot.
- [ ] **PID & Feedforward Tuning**: Tune and store production defaults for all 4 BDC motor PIDs, Yaw heading PID, and
  slope/pitch gravity feedforward (`kg`) using the web console.
- [ ] **Hardware-in-the-Loop Integration Testing**: End-to-end validation of the custom PCB under load with all 4 DC
  motors, 2 steppers, 4 servos, IMU, and companion computer UART link.
- [ ] **Battery Safety Protection**: Add low-voltage threshold detection / fault reporting based on `battery_voltage_v`.
- [ ] **Automated Testing**: Add unit and host-side protocol tests under `test/`.

---

## Build, Flash & Usage

### Prerequisites

- [PlatformIO Core](https://platformio.org/install/cli) (or CLion / VS Code with PlatformIO)
- Node.js (optional, for running the local web tuning console in `web/`; no `npm install` required)

### Firmware Commands

Run from the project root:

```bash
# Build firmware
pio run

# Upload firmware to ESP32-S3 (add --upload-port <port> if needed)
pio run --target upload

# Run cppcheck static analysis
pio check
```

### Wireless Tuning Console

1. Power on the controller and connect your computer to the 2.4 GHz Wi-Fi SoftAP **`Robot`** (default password:
   `12345678`, gateway IP: `192.168.4.1`; configurable in [`main/src/web_api.cpp`](main/src/web_api.cpp)).
2. Start the local console:
   ```bash
   cd web
   npm start
   ```
   (On Windows, you can also double-click `web/start.bat`.)
3. Open `http://localhost:3000`, enter `192.168.4.1`, and connect. See [`web/README.md`](web/README.md) for the full
   REST & WebSocket API reference.

---

## Continuous Integration

GitHub Actions ([`.github/workflows/platformio_check.yml`](.github/workflows/platformio_check.yml)) runs automatically
on pushes to `main` and non-draft pull requests targeting `main`:

1. **Static Analysis**: Runs `pio check` (`cppcheck`, failing on medium/high defects while excluding
   `managed_components/` and third-party `main/components/MahonyAHRS/`).
2. **Firmware Build**: Runs `pio run` and uploads the compiled `.bin` firmware artifacts.

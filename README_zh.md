# 机器人中央控制器（Robot Central Controller）

[English](README.md) | 简体中文

面向机器人竞赛开发的 ESP32-S3 中央控制器（包含固件、硬件原理图/PCB 与无线调参控制台）。固件基于 **PlatformIO** 与
**ESP-IDF** 构建，集成麦克纳姆轮闭环底盘控制、6 自由度惯性姿态解算、步进电机与舵机驱动、带 CRC-32 校验的上位机二进制串口通信，以及基于
Wi-Fi SoftAP 的实时遥测、调参与 OTA 升级接口。

> **项目状态：** 持续开发中。核心固件模块、硬件原理图/PCB 及无线调参前端已基本实现；实车底盘几何尺寸标定、PID
> 参数整定及完整软硬件联调仍在进行中。

---

## 目录

- [芯片选型](#芯片选型)
- [外设选型](#外设选型)
- [工程架构](#工程架构)
- [模块划分](#模块划分)
- [预期实现与开发路线](#预期实现与开发路线)
- [编译、烧录与使用](#编译烧录与使用)
- [持续集成（CI）](#持续集成ci)

---

## 芯片选型

硬件工程文件位于 [`lceda/`](lceda/) 目录。

| 类别                 | 器件 / 型号                                          | 作用与选型依据                                                                                                                                                                                                                                                |
|----------------------|------------------------------------------------------|---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| **主控 MCU**         | **ESP32-S3-WROOM-1 / 1U-N4**（`esp32-s3-devkitc-1`） | 双核 Xtensa LX7（最高 240 MHz），配备 4 MB Flash 与集成 2.4 GHz Wi-Fi。具备丰富的 GPIO 与硬件外设（2 组 MCPWM、4 路 PCNT 脉冲计数器、RMT、LEDC、I2C、UART、12 位 SAR ADC），可在 Core 0 稳定运行 100 Hz 实时闭环控制，同时将串口通信与无线遥测卸载至 Core 1。 |
| **DC-DC 降压芯片**   | **2× SCT2432STER**                                   | 同步降压转换器，将电池输入（`BAT`）稳压输出为双路 `+5V` 电源轨，满足大电流执行器（舵机）及逻辑电路供电需求。                                                                                                                                                  |
| **3.3 V 线性稳压器** | **ME6211C33M5G-N**                                   | 低压差线性稳压器（LDO），为 ESP32-S3 主控及 3.3 V 传感器提供低纹波 3.3 V 电源。                                                                                                                                                                               |
| **步进电机驱动芯片** | **2× A4988**                                         | 支持微步控制的双极性步进电机驱动模块，通过 `STEP`、`DIR`、`EN` 信号控制。                                                                                                                                                                                     |
| **电源输入保护**     | **SMBJ18A**                                          | 位于 `XT60PW-M` 电池主输入端的 TVS 瞬态抑制二极管，用于过压与浪涌保护。                                                                                                                                                                                       |

---

## 外设选型

完整引脚分配定义见 [`main/include/pin_config.h`](main/include/pin_config.h)。

| 子系统                  | 外设 / 器件                                     | MCU 接口                                            | 关键配置                                                                                                       |
|-------------------------|-------------------------------------------------|-----------------------------------------------------|----------------------------------------------------------------------------------------------------------------|
| **底盘驱动**            | 4× 带正交编码器的有刷直流电机（麦克纳姆轮布局） | **MCPWM**（Group 0 & 1）+ **PCNT**（4 个单元）      | 200 kHz PWM（10 MHz 定时器分辨率）；1540 脉冲/圈；PCNT 硬件毛刺滤波器 1000 ns。                                |
| **线性 / 辅助执行机构** | 2× 步进电机（经由 A4988 驱动）                  | **RMT**（`STEP` / `DIR` / `EN`）                    | 基于 `FastAccelStepper` 的硬件脉冲输出，支持自动使能控制。                                                     |
| **末端执行机构**        | 4× PWM 舵机                                     | **LEDC**（低速模式，Timer 0，Ch 0–3）               | 基于 `espressif/servo` 的标准舵机 PWM 角度控制。                                                               |
| **惯性测量单元（IMU）** | **GY-521（MPU6050）** 六轴加速度计 + 陀螺仪     | **I2C**（`GPIO40` SDA、`GPIO41` SCL、`GPIO39` INT） | 400 kHz 快速模式 I2C；支持安装旋转角坐标变换、死区滤波、加速度门控及 Mahony AHRS 姿态融合。                    |
| **上位机通信链路**      | 主机串口接口                                    | **UART0**（`GPIO43` TX、`GPIO44` RX）               | 115200 波特率，8N1；自定义二进制帧协议（`0xAA 0x55` 帧头 + CRC-32 校验）。                                     |
| **电池电压监测**        | 电阻分压电路（56.2 kΩ / 10 kΩ，分压比 `6.62`）  | **ADC1_CH5**（12 dB 衰减）                          | 曲线拟合校准的单次采样 ADC，1 Hz 频率下 16 次均值滤波。                                                        |
| **无线调参与 OTA**      | 片上 2.4 GHz Wi-Fi                              | **SoftAP**（`192.168.4.1`）                         | 20 MHz 带宽，关闭调制解调器休眠（`WIFI_PS_NONE`），提供低延迟 WebSocket 遥测、REST API 调参与双分区 OTA 升级。 |
| **USB 接口**            | USB Type-C 与 USB-A                             | **USB**（`GPIO19` D-、`GPIO20` D+）                 | 固件烧录、调试及外设供电/通信。                                                                                |

---

## 工程架构

### 双核 FreeRTOS 任务划分

固件将实时性要求极高的运动控制与通信/网络任务隔离在 ESP32-S3 的两个核心上：

```mermaid
flowchart LR
    subgraph Core0["Core 0 — 实时运动控制核"]
        CTRL["ControllerTask (100 Hz)<br/>优先级: MAX-1 | 栈: 8 KB<br/>IMU -> Yaw PID -> 麦轮逆解 -> 4x BDC PID"]
    end

    subgraph Shared["共享状态与持久化存储"]
        MEM["sharing_contents<br/>(std::mutex + std::atomic)"]
        NVS["NVS Flash (pid_storage)<br/>电机/航向 PID 与 IMU 安装角"]
    end

    subgraph Core1["Core 1 — 通信与系统核"]
        UART["UARTTask (事件驱动)<br/>优先级: MAX-1 | 栈: 8 KB<br/>CRC-32 二进制上位机协议"]
        BAT["BATTask (1 Hz)<br/>优先级: MAX-2 | 栈: 4 KB<br/>校准电池电压采样"]
        WEB["WebAPITask + httpd<br/>优先级: 5 | 栈: 8 KB<br/>REST API, 10-50 Hz 二进制 WS, OTA"]
    end

    UART <--> MEM
    WEB <--> MEM
    BAT --> MEM
    CTRL <--> MEM
    WEB <--> NVS
    CTRL -.->|开机加载| NVS
```

### 控制与数据流

1. **系统启动（`app_main`）**：初始化 NVS（`pid_storage`），加载持久化的电机 PID 参数与 IMU 安装旋转角，实例化全部硬件驱动（MPU6050、4×
   BDC 电机、4× 舵机、2× 步进电机），并创建各 FreeRTOS 任务。
2. **闭环运动控制（`ControllerTask`，100 Hz）**：
    - 从 GY-521 组件读取融合后的姿态角（`yaw`、`pitch`、`roll`）。
    - 外环 **Yaw PID** 根据归一化后的航向角误差计算目标角速度（`omega`）。
    - 通过 **麦克纳姆轮逆运动学** 将底盘目标速度（`vx`、`vy`、`omega`）解算为四个轮子的目标转速（RPS）。
    - 内环执行 4 路独立的 **BDC 电机速度 PID** 控制，并支持基于俯仰角（`pitch`）的重力前馈补偿（`kg`）。
    - 支持通过 `controller_mutex` 远程安全暂停/恢复（暂停时自动停转电机，恢复时防止周期追赶尖峰）。
3. **上位机串口通信（`UARTTask`）**：基于中断驱动的 UART 事件队列解析以 `0xAA 0x55` 同步、经 `esp_crc32_le` 校验的二进制数据包，支持
   IMU 数据查询（`ACQUIRE_IMU`）、底盘速度设定（`ACQUIRE_SET_SPEED`）、舵机角度控制（`ACQUIRE_SET_SERVO`）以及步进电机速度/相对/绝对位移指令（
   `ACQUIRE_SET_STEPPER_*`）。
4. **无线遥测、调参与 OTA（`WebAPITask` + `web/`）**：
    - 广播 2.4 GHz SoftAP 热点（默认名称 `Robot`，网关 `192.168.4.1`）。
    - 通过 WebSocket（`/ws`）以可调的 `10–50 Hz` 频率推送 64 字节小端紧凑二进制遥测帧。
    - 提供 RESTful 接口（`/api/pid`、`/api/control/*`、`/api/imu/*`、`/api/info`、`/api/ota`），支持 PID 热更新与 NVS 持久化、非阻塞式
      IMU 校准以及带自动回滚保护的 OTA 固件升级。

### Flash 分区表（`4 MB`）

定义于 [`partitions.csv`](partitions.csv)：

| 分区名    | 类型 / 子类型     | 起始偏移   | 大小    | 用途                                             |
|-----------|-------------------|------------|---------|--------------------------------------------------|
| `nvs`     | `data` / `nvs`    | `0x9000`   | 20 KB   | 持久化存储 PID 参数、IMU 安装旋转角及 Wi-Fi 配置 |
| `otadata` | `data` / `ota`    | `0xE000`   | 8 KB    | OTA 活动分区记录与回滚状态                       |
| `ota_0`   | `app` / `ota_0`   | `0x10000`  | 1856 KB | 主固件分区                                       |
| `ota_1`   | `app` / `ota_1`   | `0x1E0000` | 1856 KB | 备用 OTA 固件分区                                |
| `storage` | `data` / `spiffs` | `0x3B0000` | 320 KB  | LittleFS / 文件系统存储分区                      |

---

## 模块划分

```text
.
├── .github/workflows/             # GitHub Actions CI（cppcheck 静态检查与固件构建）
├── lceda/                         # 嘉立创 EDA 专业版（.eprj3）原理图、PCB 与拼板工程
│   └── sch/Central_Controller/    # Main.esch2（主控、驱动、接口）与 Power.esch2（电源轨）
├── main/
│   ├── components/                # 可复用固件组件
│   │   ├── bdc_motor_pid/         # MCPWM + PCNT 有刷直流电机速度闭环控制器
│   │   ├── gy521/                 # MPU6050 驱动、零偏校准、旋转坐标变换与 AHRS 封装
│   │   ├── Mecanum/               # 四轮麦克纳姆轮逆运动学解算器
│   │   └── MahonyAHRS/            # [第三方开源库] Mahony AHRS 姿态融合算法
│   ├── include/
│   │   ├── pin_config.h           # 硬件 GPIO 与 ADC 通道定义
│   │   ├── my_tasks.h             # FreeRTOS 任务优先级、栈大小与共享状态结构体
│   │   ├── pid_storage.h          # PID 与 IMU 参数的 NVS 持久化接口
│   │   └── uart.h                 # 二进制 UART 协议帧定义与编译期内存布局断言
│   ├── src/
│   │   ├── main.cpp               # 程序入口、硬件初始化与任务创建
│   │   ├── controller.cpp         # 100 Hz 麦轮 + 航向 + BDC 闭环控制任务
│   │   ├── uart.cpp               # 事件驱动二进制 UART 协议解析与指令分发
│   │   ├── bat_adc.cpp            # 校准电池电压采样任务
│   │   ├── pid_storage.cpp        # NVS 读写与默认值初始化实现
│   │   ├── web_api.cpp            # SoftAP 初始化与 HTTP/WS 服务器生命周期管理
│   │   └── web_api/               # 模块化 Web API（common、http、json、ota、ws）
│   ├── CMakeLists.txt             # ESP-IDF 组件注册配置
│   └── idf_component.yml          # ESP-IDF 托管组件依赖清单
├── web/                           # 零依赖 Node.js 远程调参与实时遥测控制台
├── test/                          # PlatformIO 测试目录
├── partitions.csv                 # 4 MB 双 OTA 分区表
└── platformio.ini                 # PlatformIO 构建与 cppcheck 静态分析配置
```

### 第三方开源组件说明

- **`main/components/MahonyAHRS`** *（第三方开源库）*
  ：源自 [PaulStoffregen/MahonyAHRS](https://github.com/PaulStoffregen/MahonyAHRS)（Madgwick 实现的 Mahony AHRS
  算法），在此基础上扩展了动态时间步长 `dt` 支持，以适配变周期更新。已在 `platformio.ini` 中将其排除出工程 `cppcheck`
  静态检查范围。
- **ESP-IDF 托管组件**（见 [`main/idf_component.yml`](main/idf_component.yml)）：
    - `espressif/bdc_motor` — 基于 MCPWM 的有刷直流电机驱动
    - `espp/pid` — PID 控制器库
    - `gin66/fastaccelstepper` — 基于 RMT 的加减速步进电机驱动
    - `tny-robotics/mpu6050-esp-idf` — MPU6050 I2C 驱动
    - `espressif/servo` — 基于 LEDC 的 PWM 舵机驱动
    - `espressif/cjson` — REST API 使用的 JSON 序列化库

---

## 预期实现与开发路线

### 已实现

- [x] 基于嘉立创 EDA 专业版的中央控制器原理图与 PCB 设计（`lceda/`）。
- [x] 双核 FreeRTOS 多任务架构（`ControllerTask`、`UARTTask`、`BATTask`、`WebAPITask`）。
- [x] 四路 BDC 电机速度闭环控制（MCPWM + 正交编码器 PCNT + PID）及麦克纳姆轮逆运动学解算。
- [x] GY-521（MPU6050）数据采集、安装角旋转变换、死区与加速度门控、非阻塞 300 点校准及 Mahony AHRS 姿态解算。
- [x] 两路步进电机（A4988 + RMT）与四路舵机（LEDC）驱动控制。
- [x] 带 CRC-32 校验的上位机二进制 UART 通信协议。
- [x] 校准后的电池电压 ADC 监测。
- [x] PID 参数与 IMU 安装旋转角的 NVS 掉电持久化。
- [x] Wi-Fi SoftAP REST API、10–50 Hz 二进制 WebSocket 遥测流、双分区 OTA 升级及独立 Web 调参控制台（`web/`）。

### 待完成 / 计划项

- [ ] **实车底盘参数标定**：实测机器人轴距与轮距（更新 [`main/src/controller.cpp`](main/src/controller.cpp) 中的占位常量
  `W`、`H`），并在实车上复核轮径与编码器每圈脉冲数。
- [ ] **PID 与前馈参数整定**：借助 Web 控制台完成 4 路 BDC 电机 PID、Yaw 航向角 PID 以及坡道重力前馈系数（`kg`）的整定并固化默认值。
- [ ] **硬件在环（HIL）整机联调**：在定制 PCB 带载条件下，完成四路直流电机、两路步进电机、四路舵机、IMU 及上位机 UART
  链路的端到端集成测试。
- [ ] **电池低压保护**：基于 `battery_voltage_v` 增加低电压阈值告警与安全保护逻辑。
- [ ] **自动化测试**：在 `test/` 目录下补充单元测试与上位机协议测试用例。

---

## 编译、烧录与使用

### 环境依赖

- [PlatformIO Core](https://platformio.org/install/cli)（或安装有 PlatformIO 插件的 CLion / VS Code）
- Node.js（可选，用于启动 `web/` 本地调参控制台，无需执行 `npm install`）

### 固件常用命令

在项目根目录执行：

```bash
# 编译固件
pio run

# 烧录固件到 ESP32-S3（如需指定串口可附加 --upload-port <port>）
pio run --target upload

# 运行 cppcheck 静态代码分析
pio check
```

### 无线调参控制台

1. 给控制器上电，将电脑连接至 2.4 GHz Wi-Fi 热点 **`Robot`**（默认密码 `12345678`，默认网关 IP `192.168.4.1`，可在 [
   `main/src/web_api.cpp`](main/src/web_api.cpp) 中修改）。
2. 启动本地前端服务：
   ```bash
   cd web
   npm start
   ```
   （Windows 用户也可直接双击运行 `web/start.bat`。）
3. 浏览器访问 `http://localhost:3000`，输入 `192.168.4.1` 点击连接即可。完整 REST 与 WebSocket API 文档见 [
   `web/README.md`](web/README.md)。

---

## 持续集成（CI）

GitHub Actions（[`.github/workflows/platformio_check.yml`](.github/workflows/platformio_check.yml)）会在推送至 `main`
分支以及针对 `main` 的非草稿 Pull Request 上自动执行：

1. **静态分析**：运行 `pio check`（`cppcheck`，遇到中等及以上严重级别缺陷时失败；自动排除 `managed_components/` 与第三方库
   `main/components/MahonyAHRS/`）。
2. **固件构建**：运行 `pio run` 并在成功后上传编译产物（`.bin` 固件包）。

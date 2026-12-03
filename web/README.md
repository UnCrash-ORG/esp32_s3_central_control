# Robot 远程调参前端控制台 (`web/`)

本目录为独立于 ESP32 固件之外运行的前端调参 Web 应用（零第三方依赖，支持无外网的局域网路由器/比赛场地热点离线使用）。

## 1. 启动前端

确保电脑已安装 Node.js（无需执行 `npm install`）：

- **方式一（Windows 双击启动）**：直接双击运行 `web/start.bat`，会自动启动本地服务并打开浏览器 `http://localhost:3000`。
- **方式二（命令行启动）**：
  ```powershell
  cd web
  npm start
  ```
  浏览器访问 `http://localhost:3000`。

> 若手头暂时未连接硬件，可点击页面右上角的 **「离线演示」** 按钮预览完整实时曲线与调参交互。

## 2. 固件端 SoftAP 热点说明

在 `main/src/web_api.cpp` 顶部可修改芯片自发 2.4GHz WiFi 热点名称与密码：

```cpp
#define ROBOT_WIFI_SSID "Robot"
#define ROBOT_WIFI_PASS "12345678"
```

- 芯片开机后直接广播名为 `Robot`（密码 `12345678`）的 2.4GHz WiFi 热点，默认网关 IP 固定为 **`192.168.4.1`**。
- 电脑连接该 WiFi 后，在页面右上角填入 `192.168.4.1` 点击 **「连接设备」** 即可点对点直连（无路由器中转开销）。

## 3. WebSocket 与 HTTP RESTful API 一览

| 协议 / 方法 | 路径                  | 说明                                                                                                    |
|-------------|-----------------------|---------------------------------------------------------------------------------------------------------|
| `WS`        | `/ws`                 | 实时高速二进制遥测流（64B 小端紧凑结构体，支持 `10~50Hz` 动态调频与 `ping/pong` 延迟测量）              |
| `GET`       | `/api/info`           | 查询固件工程名、版本、编译时间、当前运行分区、WiFi RSSI、剩余堆内存                                     |
| `GET`       | `/api/telemetry`      | 单次 JSON 遥测快照（保留供命令行调试）                                                                  |
| `GET`       | `/api/pid`            | 读取四个 BDC 电机与 Yaw 航向角控制器在 NVS 中持久化的 PID 参数                                          |
| `PUT`       | `/api/pid/{1..4}`     | 热更新单个 BDC 电机 PID 参数并持久化写入 NVS                                                            |
| `PUT`       | `/api/pid/yaw`        | 热更新 Yaw 航向角 PID 参数并持久化写入 NVS                                                              |
| `PUT`       | `/api/pid`            | 批量热更新全部四个 BDC 电机（及可选 Yaw）PID 参数并持久化写入 NVS                                       |
| `GET`       | `/api/control/target` | 读取当前目标速度（`vx`、`vy`、`yaw_rad` / `yaw_deg`）                                                   |
| `PUT`       | `/api/control/target` | 远程设置目标速度（`vx`、`vy`、`yaw_rad` / `yaw_deg`）                                                   |
| `GET`       | `/api/control/state`  | 查询 `ControllerTask` 当前是否处于运行状态                                                              |
| `PUT`       | `/api/control/state`  | 通过 `controller_mutex` 远程暂停或恢复 `ControllerTask`（暂停时自动停转电机）                           |
| `GET`       | `/api/imu/config`     | 读取当前生效并持久化在 NVS 中的 IMU 安装旋转角（弧度与角度）                                            |
| `PUT`       | `/api/imu/config`     | 修改 IMU 安装旋转角、刷新 `sin/cos` 缓存、归零 AHRS 并持久化写入 NVS                                    |
| `POST`      | `/api/imu/reset_ahrs` | 重置 Mahony AHRS 四元数与积分项，将姿态/航向归零                                                        |
| `POST`      | `/api/imu/calibrate`  | 触发非阻塞式 300 点（3 秒）加速度计水平零偏 + 陀螺仪零偏同步重校准                                      |
| `POST`      | `/api/ota`            | 以 `application/octet-stream` 上传 `.pio/build/esp32-s3-devkitc-1/firmware.bin` 完成 OTA 升级并自动重启 |

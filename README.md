# 嵌赛项目说明

本文件夹包含一个面向 RK3588 平台的无人机目标检测与云台跟踪 Web 系统。系统使用 YOLOv8/RKNN 模型进行目标检测，通过 Flask + Socket.IO 提供网页端监控与控制界面，并通过 CH340 USB-TTL 与 STM32 通信，由 STM32 继续负责总线舵机控制。

## 项目功能

- 基于 RK3588 NPU 运行 RKNN 推理模型
- 通过摄像头采集画面并进行无人机目标检测
- 在 Web 页面中显示检测画面、运行状态和遥测信息
- 根据目标中心偏差计算云台 yaw/pitch 调整量
- 通过串口向 STM32 下发云台角度控制指令
- 支持无串口的 dry-run 调试模式

## 目录结构

```text
.
├── README.md
└── 嵌赛
    ├── app.py
    ├── index.html
    ├── rknn_web_gimbal_tracker.py
    ├── run_rk3588_web.sh
    ├── RK3588_DEPLOY.md
    ├── best.onnx
    ├── best_yolov8_drone_rk3588_640_fp.rknn
    └── rknn_test_outputs/
```

## 主要文件说明

| 文件 | 说明 |
| --- | --- |
| `嵌赛/app.py` | Web 后端入口，提供页面、任务启动/停止接口和 Socket.IO 通信 |
| `嵌赛/index.html` | Web 前端页面 |
| `嵌赛/rknn_web_gimbal_tracker.py` | RKNN 推理、视频流、目标跟踪和 STM32 串口通信主逻辑 |
| `嵌赛/run_rk3588_web.sh` | RK3588 上的一键启动脚本 |
| `嵌赛/RK3588_DEPLOY.md` | RK3588 部署、接线和运行说明 |
| `嵌赛/best.onnx` | 原始 ONNX 模型 |
| `嵌赛/best_yolov8_drone_rk3588_640_fp.rknn` | 面向 RK3588 的 RKNN 模型 |

## 运行环境

建议在 RK3588 开发板上运行，基础环境包括：

- Python 3
- Flask
- flask-cors
- flask-socketio
- opencv-python
- numpy
- python-socketio
- pyserial
- rknn-toolkit-lite2 / rknnlite
- 可用摄像头设备，例如 `/dev/video21`
- CH340 USB-TTL 串口设备，例如 `/dev/ttyUSB0`

## RK3588 启动方式

进入项目目录：

```bash
cd ~/Desktop/anti_drone_system
chmod +x run_rk3588_web.sh
./run_rk3588_web.sh
```

脚本默认使用以下配置：

```bash
TRACKER_MODE=rknn_gimbal
TRACKER_MODEL=best_yolov8_drone_rk3588_640_fp.rknn
TRACKER_CAMERA=/dev/video21
TRACKER_SERIAL_PORT=/dev/ttyUSB0
APP_PORT=5000
```

如果串口号不同，可以这样启动：

```bash
TRACKER_SERIAL_PORT=/dev/ttyUSB1 ./run_rk3588_web.sh
```

如果只想调试识别和网页，不连接 STM32，可以启用 dry-run：

```bash
TRACKER_DRY_RUN=1 ./run_rk3588_web.sh
```

启动后，在浏览器打开：

```text
http://<RK3588-IP>:5000
```

然后在页面中启动检测任务。

## 本地调试

在电脑上调试 Web 后端时，可以进入 `嵌赛` 目录后运行：

```bash
python app.py
```

注意：Flask 默认会从 `templates/index.html` 加载页面。如果本地运行时出现模板找不到的问题，请将 `index.html` 放到 `templates` 文件夹中，或根据实际路径调整 `app.py` 的模板目录配置。

## STM32 与云台通信

RK3588 不直接驱动总线舵机，只负责向 STM32 下发目标角度。STM32 保持原有 Keil5 固件逻辑，继续负责舵机控制。

CH340 USB-TTL 与 STM32 USART1 接线：

```text
CH340 TXD  -> STM32 PA10 / USART1_RX
CH340 RXD  -> STM32 PA9  / USART1_TX
CH340 GND  -> STM32 GND
```

STM32 与总线舵机接线：

```text
STM32 PA2 / USART2_TX half-duplex -> 总线舵机信号线
舵机电源 +                         -> 外部舵机电源 +
舵机电源 GND                       -> 外部舵机电源 GND
STM32 GND                          -> 外部舵机电源 GND
CH340 GND                          -> 共地
```

## 注意事项

- 不要将 8V 电源直接接入 STM32 的 5V 引脚。
- 舵机建议使用独立外部供电，不要由 STM32 5V 引脚供电。
- RK3588、STM32、舵机电源需要共地。
- 运行前请确认摄像头设备号和串口设备号是否正确。
- 更多 RK3588 部署细节请参考 `嵌赛/RK3588_DEPLOY.md`。


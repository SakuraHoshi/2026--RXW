# RK3588 Web + STM32 Gimbal Deployment

This project keeps the existing STM32 Keil5 firmware unchanged. RK3588 runs the
web backend, RKNN inference, camera capture, and sends target yaw/pitch commands
to STM32 through CH340 USB-TTL. STM32 continues to drive the bus servos.

## Files to copy to RK3588

Copy the whole project folder to:

```bash
/home/elf/Desktop/anti_drone_system
```

Make sure these files exist on RK3588:

```bash
app.py
templates/index.html
run_rk3588_web.sh
RKNN/test_rknn_orbbec_color.py
RKNN/rknn_web_gimbal_tracker.py
best_yolov8_drone_rk3588_640_fp.rknn
```

## RK3588 runtime checks

```bash
cd ~/Desktop/anti_drone_system
~/miniconda3/envs/rknn_env/bin/python3 -c "from rknnlite.api import RKNNLite; print('RKNNLite ok')"
v4l2-ctl -d /dev/video21 --list-formats-ext
ls -l /dev/ttyUSB*
```

If `/dev/ttyUSB0` is different, start with:

```bash
TRACKER_SERIAL_PORT=/dev/ttyUSB1 ./run_rk3588_web.sh
```

## Optional NPU load watcher

Normal users may not read `/sys/kernel/debug/rknpu/load`. Start this once after
boot if the web page needs NPU load text:

```bash
sudo sh -c 'nohup sh -c "while true; do cat /sys/kernel/debug/rknpu/load > /tmp/rknpu_load; chmod 644 /tmp/rknpu_load; sleep 0.2; done" >/tmp/rknpu_load_watcher.log 2>&1 &'
```

## Start web system

```bash
cd ~/Desktop/anti_drone_system
chmod +x run_rk3588_web.sh
./run_rk3588_web.sh
```

Open from Windows:

```text
http://<RK3588-IP>:5000
```

Click "start detection" on the page. The backend will start
`RKNN/rknn_web_gimbal_tracker.py`.

## Wiring

RK3588 does not directly control the bus servo. It only talks to STM32.

CH340 USB-TTL to STM32 USART1:

```text
CH340 TXD  -> STM32 PA10 / USART1_RX
CH340 RXD  -> STM32 PA9  / USART1_TX
CH340 GND  -> STM32 GND
```

STM32 to bus servo:

```text
STM32 PA2 / USART2_TX half-duplex -> bus servo signal line
Servo power +                    -> external servo supply +
Servo power GND                  -> external servo supply GND
STM32 GND                        -> external servo supply GND
CH340 GND                        -> common GND
```

Power notes:

- Do not connect an 8 V supply directly to the STM32 5 V pin.
- Use a buck converter to regulated 5 V for STM32, or use a board VIN input
  only if that board explicitly supports the input voltage.
- Bus servos should use their own suitable external supply. Do not power them
  from the STM32 5 V pin.

## Control behavior

- Before a valid STM32 angle feedback is received, RK3588 will not send a
  default target angle to the gimbal.
- When no target is detected, RK3588 does not command a new angle.
- When a target is detected, RK3588 uses the target center error in the image
  to update yaw/pitch and sends the command frame to STM32.

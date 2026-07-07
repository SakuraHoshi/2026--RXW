import argparse
import base64
import os
import queue
import struct
import threading
import time

import cv2
import numpy as np
import socketio

from test_rknn_orbbec_color import (
    LatestFrameReader,
    draw_detections,
    init_rknn,
    open_color_camera,
    parse_camera,
    parse_yolov8_output,
    prepare_input,
    read_npu_usage,
)

try:
    import serial
except ImportError:
    serial = None


class PID:
    def __init__(self, kp, ki, kd, output_limit=None, integral_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None

    def reset(self):
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None

    def update(self, error):
        now = time.monotonic()
        if self.last_time is None:
            self.last_time = now
            self.last_error = error
            output = self.kp * error
        else:
            dt = max(now - self.last_time, 1e-3)
            self.integral += error * dt
            if self.integral_limit is not None:
                self.integral = max(-self.integral_limit, min(self.integral, self.integral_limit))
            derivative = (error - self.last_error) / dt
            output = self.kp * error + self.ki * self.integral + self.kd * derivative
            self.last_error = error
            self.last_time = now

        if self.output_limit is not None:
            output = max(-self.output_limit, min(output, self.output_limit))
        return output


class STM32GimbalLink:
    """
    RK3588 -> STM32:
        AA 55 yaw_hi yaw_lo pitch_hi pitch_lo checksum

    STM32 -> RK3588:
        AB 56 yaw_hi yaw_lo pitch_hi pitch_lo status checksum

    This matches the existing Keil5 firmware. Do not change STM32 code.
    """

    def __init__(self, port, baudrate, dry_run=False):
        self.dry_run = dry_run
        self.serial = None
        self.rx_buffer = bytearray()
        self.last_feedback = None
        self.last_feedback_status = None
        self.last_tx_log_time = 0.0
        if dry_run:
            print("[serial] dry-run enabled")
            return
        if serial is None:
            raise RuntimeError("pyserial is required: pip install pyserial")
        self.serial = serial.Serial(port, baudrate, timeout=0.02, write_timeout=0.02)
        print(f"[serial] opened {port} @ {baudrate}")

    def send_angles(self, yaw_deg, pitch_deg):
        if self.dry_run:
            return
        yaw_raw = int(round(yaw_deg * 100.0))
        pitch_raw = int(round(pitch_deg * 100.0))
        frame = bytearray([0xAA, 0x55])
        frame.extend(struct.pack(">H", yaw_raw))
        frame.extend(struct.pack(">H", pitch_raw))
        frame.append(sum(frame) & 0xFF)
        self.serial.write(frame)

        now = time.monotonic()
        if now - self.last_tx_log_time >= 0.5:
            print(f"[serial] tx yaw={yaw_deg:.2f} pitch={pitch_deg:.2f} frame={frame.hex(' ')}", flush=True)
            self.last_tx_log_time = now

    def read_feedback(self):
        if self.dry_run or self.serial is None:
            return self.last_feedback

        waiting = self.serial.in_waiting
        if waiting:
            self.rx_buffer.extend(self.serial.read(waiting))

        while len(self.rx_buffer) >= 8:
            if self.rx_buffer[0] != 0xAB or self.rx_buffer[1] != 0x56:
                del self.rx_buffer[0]
                continue
            frame = bytes(self.rx_buffer[:8])
            if (sum(frame[:7]) & 0xFF) != frame[7]:
                del self.rx_buffer[0]
                continue
            yaw_raw = (frame[2] << 8) | frame[3]
            pitch_raw = (frame[4] << 8) | frame[5]
            self.last_feedback = {
                "stm32_yaw": yaw_raw / 100.0,
                "stm32_pitch": pitch_raw / 100.0,
                "stm32_status": frame[6],
            }
            if frame[6] != self.last_feedback_status:
                print(
                    f"[serial] rx status=0x{frame[6]:02X} "
                    f"yaw={self.last_feedback['stm32_yaw']:.2f} "
                    f"pitch={self.last_feedback['stm32_pitch']:.2f}",
                    flush=True,
                )
                self.last_feedback_status = frame[6]
            del self.rx_buffer[:8]
        return self.last_feedback

    def close(self):
        if self.serial:
            self.serial.close()


class GimbalTracker:
    def __init__(
        self,
        port,
        baudrate,
        image_width,
        image_height,
        dry_run=False,
        yaw_sign=-1.0,
        pitch_sign=-1.0,
        dead_zone_px=16.0,
        kp=0.010,
        ki=0.0,
        kd=0.002,
        max_delta_deg=1.2,
        pitch_gain=1.8,
        confirm_frames=1,
    ):
        self.link = STM32GimbalLink(port, baudrate, dry_run=dry_run)
        self.image_width = image_width
        self.image_height = image_height
        self.yaw_angle = 135.0
        self.pitch_angle = 135.0
        self.last_sent_yaw = None
        self.last_sent_pitch = None
        self.has_feedback_sync = False
        self.send_epsilon_deg = 0.05
        self.yaw_min = 10.0
        self.yaw_max = 260.0
        self.pitch_min = 40.0
        self.pitch_max = 220.0
        self.dead_zone_px = dead_zone_px
        self.yaw_sign = yaw_sign
        self.pitch_sign = pitch_sign
        self.pitch_gain = pitch_gain
        self.yaw_pid = PID(kp, ki, kd, output_limit=max_delta_deg, integral_limit=500.0)
        self.pitch_pid = PID(kp, ki, kd, output_limit=max_delta_deg, integral_limit=500.0)
        self.confirm_frames = max(1, int(confirm_frames))
        self.detect_streak = 0
        self.tracking_active = False

    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(value, max_value))

    def send_current_angles(self, force=False):
        changed = (
            self.last_sent_yaw is None
            or self.last_sent_pitch is None
            or abs(self.yaw_angle - self.last_sent_yaw) >= self.send_epsilon_deg
            or abs(self.pitch_angle - self.last_sent_pitch) >= self.send_epsilon_deg
        )
        if force or changed:
            self.link.send_angles(self.yaw_angle, self.pitch_angle)
            self.last_sent_yaw = self.yaw_angle
            self.last_sent_pitch = self.pitch_angle

    def sync_from_feedback(self, feedback):
        if not feedback:
            return False
        status = int(feedback.get("stm32_status", 0))
        if (status & 0x03) != 0x03:
            return False
        if not isinstance(feedback.get("stm32_yaw"), (int, float)):
            return False
        if not isinstance(feedback.get("stm32_pitch"), (int, float)):
            return False
        self.yaw_angle = self.clamp(float(feedback["stm32_yaw"]), self.yaw_min, self.yaw_max)
        self.pitch_angle = self.clamp(float(feedback["stm32_pitch"]), self.pitch_min, self.pitch_max)
        self.last_sent_yaw = self.yaw_angle
        self.last_sent_pitch = self.pitch_angle
        self.has_feedback_sync = True
        return True

    def update_target(self, target_x, target_y, valid=True, feedback=None):
        if not valid:
            self.detect_streak = 0
            if self.tracking_active:
                self.sync_from_feedback(feedback)
            self.tracking_active = False
            self.yaw_pid.reset()
            self.pitch_pid.reset()
            return self.yaw_angle, self.pitch_angle

        self.detect_streak += 1
        if self.detect_streak < self.confirm_frames:
            if not self.tracking_active:
                self.sync_from_feedback(feedback)
            self.yaw_pid.reset()
            self.pitch_pid.reset()
            return self.yaw_angle, self.pitch_angle

        if not self.tracking_active:
            if not self.sync_from_feedback(feedback) and not self.has_feedback_sync:
                self.yaw_pid.reset()
                self.pitch_pid.reset()
                return self.yaw_angle, self.pitch_angle
            self.tracking_active = True
            self.yaw_pid.reset()
            self.pitch_pid.reset()

        error_x = target_x - self.image_width * 0.5
        error_y = target_y - self.image_height * 0.5
        if abs(error_x) < self.dead_zone_px:
            error_x = 0.0
        if abs(error_y) < self.dead_zone_px:
            error_y = 0.0

        yaw_delta = self.yaw_pid.update(error_x)
        pitch_delta = self.pitch_pid.update(error_y) * self.pitch_gain
        self.yaw_angle = self.clamp(self.yaw_angle + self.yaw_sign * yaw_delta, self.yaw_min, self.yaw_max)
        self.pitch_angle = self.clamp(self.pitch_angle + self.pitch_sign * pitch_delta, self.pitch_min, self.pitch_max)
        self.send_current_angles(force=True)
        return self.yaw_angle, self.pitch_angle

    def wait_initial_feedback(self, timeout_s=1.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            feedback = self.poll_feedback()
            if self.sync_from_feedback(feedback):
                print(
                    f"[serial] initial sync yaw={self.yaw_angle:.2f} pitch={self.pitch_angle:.2f}",
                    flush=True,
                )
                return True
            time.sleep(0.01)
        print("[serial] initial feedback not available; tracking waits for STM32 feedback", flush=True)
        return False

    def manual_nudge(self, direction, step_deg=5.0):
        self.sync_from_feedback(self.poll_feedback())
        if direction == "left":
            self.yaw_angle -= step_deg
        elif direction == "right":
            self.yaw_angle += step_deg
        elif direction == "up":
            self.pitch_angle -= step_deg
        elif direction == "down":
            self.pitch_angle += step_deg
        else:
            return self.yaw_angle, self.pitch_angle
        self.yaw_angle = self.clamp(self.yaw_angle, self.yaw_min, self.yaw_max)
        self.pitch_angle = self.clamp(self.pitch_angle, self.pitch_min, self.pitch_max)
        self.yaw_pid.reset()
        self.pitch_pid.reset()
        self.send_current_angles(force=True)
        return self.yaw_angle, self.pitch_angle

    def poll_feedback(self):
        return self.link.read_feedback()

    def close(self):
        self.link.close()


def connect_socket(server_url, tracker):
    sio = socketio.Client(reconnection=True, reconnection_attempts=0)

    @sio.event
    def connect():
        print(f"[socket] connected: {server_url}")

    @sio.event
    def disconnect():
        print("[socket] disconnected")

    @sio.on("manual_gimbal")
    def handle_manual_gimbal(data):
        direction = data.get("direction") if isinstance(data, dict) else None
        yaw, pitch = tracker.manual_nudge(direction)
        print(f"[manual] direction={direction} yaw={yaw:.1f} pitch={pitch:.1f}")

    try:
        sio.connect(server_url, wait_timeout=2, transports=["websocket"])
    except Exception as exc:
        print(f"[socket] backend unavailable, running locally: {exc}")
    return sio


def emit_frame(sio, frame, jpeg_quality):
    if not sio.connected:
        return
    ok, img_buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
    if ok:
        sio.emit(
            "video_frame",
            {
                "ts": time.time(),
                "image": base64.b64encode(img_buffer).decode("utf-8"),
            },
        )


def emit_dashboard(sio, detection, yaw, pitch, fps, npu_usage, feedback):
    if not sio.connected:
        return
    if detection:
        x1, y1, x2, y2 = detection["box"]
        target_x = (x1 + x2) * 0.5
        target_y = (y1 + y2) * 0.5
        error_x = target_x - 320.0
        error_y = target_y - 240.0
        conf = detection["score"]
    else:
        target_x = 0.0
        target_y = 0.0
        error_x = 0.0
        error_y = 0.0
        conf = 0.0
    payload = {
        "lat": 34.2658,
        "lng": 108.9541,
        "drone_count": 1 if detection else 0,
        "confidence": round(conf, 4),
        "distance": 0.0,
        "target_x": round(target_x, 1),
        "target_y": round(target_y, 1),
        "error_x": round(error_x, 1),
        "error_y": round(error_y, 1),
        "yaw": round(yaw, 2),
        "pitch": round(pitch, 2),
        "fps": round(fps, 1),
        "npu": npu_usage,
        "timestamp": time.strftime("%H:%M:%S"),
    }
    if feedback:
        payload.update(feedback)
    sio.emit("rk3588_telemetry", payload)


def put_latest(q, item):
    if q.full():
        try:
            q.get_nowait()
        except queue.Empty:
            pass
    q.put(item)


def main():
    parser = argparse.ArgumentParser(description="RK3588 RKNN web + STM32 gimbal tracker")
    parser.add_argument("--model", default="best_yolov8_drone_rk3588_640_fp.rknn")
    parser.add_argument("--camera", default="/dev/video21")
    parser.add_argument("--backend", default="v4l2", choices=["auto", "v4l2", "obsensor", "any"])
    parser.add_argument("--fourcc", default="MJPG")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--camera-fps", type=int, default=30)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--conf", type=float, default=0.55)
    parser.add_argument("--iou", type=float, default=0.45)
    parser.add_argument("--max-candidates", type=int, default=80)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--server", default="http://127.0.0.1:5000")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--yaw-sign", type=float, choices=[-1.0, 1.0], default=-1.0)
    parser.add_argument("--pitch-sign", type=float, choices=[-1.0, 1.0], default=-1.0)
    parser.add_argument("--dead-zone", type=float, default=16.0)
    parser.add_argument("--kp", type=float, default=0.010)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.002)
    parser.add_argument("--max-delta", type=float, default=1.2)
    parser.add_argument("--pitch-gain", type=float, default=1.8)
    parser.add_argument("--confirm-frames", type=int, default=1)
    parser.add_argument("--stream-hz", type=float, default=20.0)
    parser.add_argument("--telemetry-hz", type=float, default=10.0)
    parser.add_argument("--jpeg-quality", type=int, default=50)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--display-scale", type=float, default=1.0)
    args = parser.parse_args()

    tracker = GimbalTracker(
        args.port,
        args.baudrate,
        args.width,
        args.height,
        dry_run=args.dry_run,
        yaw_sign=args.yaw_sign,
        pitch_sign=args.pitch_sign,
        dead_zone_px=args.dead_zone,
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
        max_delta_deg=args.max_delta,
        pitch_gain=args.pitch_gain,
        confirm_frames=args.confirm_frames,
    )
    tracker.wait_initial_feedback(timeout_s=1.0)
    sio = connect_socket(args.server, tracker)

    camera = parse_camera(args.camera)
    cap = open_color_camera(camera, args.width, args.height, args.fourcc, args.backend, args.camera_fps)
    reader = LatestFrameReader(cap)

    input_queue = queue.Queue(maxsize=max(2, args.workers * 2))
    output_queue = queue.Queue(maxsize=max(2, args.workers * 2))
    stop_event = threading.Event()
    contexts = []
    worker_specs = ["0", "1", "2"][: max(1, min(3, args.workers))]

    def worker_loop(spec, ctx):
        while not stop_event.is_set():
            try:
                frame_id, frame, submit_time = input_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                input_tensor, ratio, pad, pre_ms = prepare_input(frame, args.imgsz, True)
                infer_start = time.time()
                outputs = ctx.inference(inputs=[input_tensor], data_format="nhwc")
                infer_ms = (time.time() - infer_start) * 1000.0
                detections = parse_yolov8_output(
                    outputs,
                    args.conf,
                    args.iou,
                    ratio,
                    pad,
                    frame.shape,
                    args.max_candidates,
                    True,
                )
                put_latest(
                    output_queue,
                    {
                        "frame_id": frame_id,
                        "frame": frame,
                        "detections": detections,
                        "pre_ms": pre_ms,
                        "infer_ms": infer_ms,
                        "latency_ms": (time.time() - submit_time) * 1000.0,
                        "core": spec,
                    },
                )
            except Exception as exc:
                print(f"[worker {spec}] {exc}", flush=True)

    try:
        for spec in worker_specs:
            contexts.append((spec, init_rknn(args.model, spec)))
        for spec, ctx in contexts:
            threading.Thread(target=worker_loop, args=(spec, ctx), daemon=True).start()

        frame_id = 0
        fps = 0.0
        completed = 0
        last_fps_time = time.time()
        last_stream_time = 0.0
        last_telemetry_time = 0.0
        npu_usage = "N/A"
        latest = None
        print(f"[rknn-web] workers={len(contexts)} cores={','.join(worker_specs)}")

        while True:
            frame = reader.read(timeout=0.005)
            if frame is not None:
                put_latest(input_queue, (frame_id, frame, time.time()))
                frame_id += 1

            drained = False
            while True:
                try:
                    latest = output_queue.get_nowait()
                    completed += 1
                    drained = True
                except queue.Empty:
                    break
            if latest is None:
                time.sleep(0.001)
                continue

            now = time.time()
            if now - last_fps_time >= 1.0:
                fps = completed / max(now - last_fps_time, 1e-6)
                completed = 0
                last_fps_time = now
                npu_usage = read_npu_usage()

            detections = latest["detections"]
            best = detections[0] if detections else None
            feedback = tracker.poll_feedback()
            if best:
                x1, y1, x2, y2 = best["box"]
                target_x = (x1 + x2) * 0.5
                target_y = (y1 + y2) * 0.5
                yaw, pitch = tracker.update_target(target_x, target_y, valid=True, feedback=feedback)
            else:
                yaw, pitch = tracker.update_target(0.0, 0.0, valid=False, feedback=feedback)

            display = latest["frame"].copy()
            stage_text = f"core {latest['core']} infer {latest['infer_ms']:.1f}ms lat {latest['latency_ms']:.0f}ms"
            draw_detections(display, detections, fps, latest["infer_ms"], npu_usage, stage_text)

            if sio.connected and now - last_stream_time >= 1.0 / max(args.stream_hz, 1e-3):
                emit_frame(sio, display, args.jpeg_quality)
                last_stream_time = now
            if sio.connected and (drained or now - last_telemetry_time >= 1.0 / max(args.telemetry_hz, 1e-3)):
                emit_dashboard(sio, best, yaw, pitch, fps, npu_usage, feedback)
                last_telemetry_time = now

            if args.show:
                shown = display
                if args.display_scale > 0 and abs(args.display_scale - 1.0) > 1e-3:
                    shown = cv2.resize(shown, None, fx=args.display_scale, fy=args.display_scale, interpolation=cv2.INTER_AREA)
                cv2.imshow("RKNN Web Gimbal Tracker", shown)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
    finally:
        stop_event.set()
        for _, ctx in contexts:
            ctx.release()
        reader.stop()
        cap.release()
        tracker.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

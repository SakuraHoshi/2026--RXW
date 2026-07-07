import os
import signal
import subprocess
import sys
from pathlib import Path

from flask import Flask, jsonify, render_template, request
from flask_cors import CORS
from flask_socketio import SocketIO, emit


app = Flask(__name__)
CORS(app)
socketio = SocketIO(
    app,
    cors_allowed_origins="*",
    max_http_buffer_size=8 * 1024 * 1024,
)

tracker_process = None


def tracker_script_path():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    tracker_mode = os.environ.get("TRACKER_MODE", "gimbal_vision")
    if tracker_mode == "rknn_gimbal":
        return os.path.join(base_dir, "RKNN", "rknn_web_gimbal_tracker.py")
    if tracker_mode == "gimbal_vision":
        return os.path.join(base_dir, "舵机", "舵机", "rk3588_gimbal_tracker.py")
    if tracker_mode == "legacy_orbbec":
        return os.path.join(base_dir, "sim_edge_node.py")
    return os.path.join(base_dir, "drone_servo_tracker.py")


def tracker_python_path():
    configured = os.environ.get("TRACKER_PYTHON")
    if configured:
        return configured

    anti_drone_python = r"D:\haihangsaiconda\envs\anti_drone\python.exe"
    if os.path.exists(anti_drone_python):
        return anti_drone_python

    return sys.executable


def tracker_log_path():
    log_dir = Path(__file__).resolve().parent / "Log"
    log_dir.mkdir(exist_ok=True)
    return log_dir / "tracker.log"


def app_port():
    return int(os.environ.get("APP_PORT", "5000"))


def tracker_is_running():
    return tracker_process is not None and tracker_process.poll() is None


def stop_tracker_process():
    global tracker_process

    if not tracker_is_running():
        tracker_process = None
        return {"status": "success", "message": "检测任务未运行"}

    if os.name == "nt":
        tracker_process.terminate()
    else:
        os.killpg(os.getpgid(tracker_process.pid), signal.SIGTERM)

    try:
        tracker_process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        tracker_process.kill()
        tracker_process.wait(timeout=3)

    tracker_process = None
    return {"status": "success", "message": "检测任务已停止"}


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/task/start", methods=["POST"])
def start_task():
    global tracker_process

    if tracker_is_running():
        return jsonify({"status": "running", "message": "检测任务已在运行"})

    script = tracker_script_path()
    if not os.path.exists(script):
        return jsonify({"status": "error", "message": f"找不到追踪脚本: {script}"}), 500

    camera_index = os.environ.get("TRACKER_CAMERA", "0")
    tracker_mode = os.environ.get("TRACKER_MODE", "gimbal_vision")
    default_camera_source = "opencv" if os.name == "nt" else "orbbec"
    camera_source = os.environ.get("TRACKER_CAMERA_SOURCE", default_camera_source)
    openni2_dir = os.environ.get(
        "TRACKER_OPENNI2_DIR",
        r"C:\Users\18347\Documents\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows_x64\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows\Win64-Release\tools\NiViewer",
    )
    default_model = (
        "best_yolov8_drone_rk3588_640_fp.rknn"
        if tracker_mode == "rknn_gimbal"
        else os.path.join("Anti_Drone_Run", "v2_pro_model2", "weights", "best.pt")
    )
    model_path = os.environ.get("TRACKER_MODEL", default_model)
    serial_port = os.environ.get("TRACKER_SERIAL_PORT", "COM4" if os.name == "nt" else "/dev/ttyUSB0")
    yaw_sign = os.environ.get("TRACKER_YAW_SIGN", "-1")
    pitch_sign = os.environ.get("TRACKER_PITCH_SIGN", "-1")
    dead_zone = os.environ.get("TRACKER_DEAD_ZONE", "16")
    pid_kp = os.environ.get("TRACKER_PID_KP", "0.010")
    pid_ki = os.environ.get("TRACKER_PID_KI", "0.0")
    pid_kd = os.environ.get("TRACKER_PID_KD", "0.002")
    max_delta = os.environ.get("TRACKER_MAX_DELTA", "1.2")
    pitch_gain = os.environ.get("TRACKER_PITCH_GAIN", "1.8")
    confirm_frames = os.environ.get("TRACKER_CONFIRM_FRAMES", "1")
    default_dry_run = "0" if tracker_mode == "gimbal_vision" else ("1" if os.name == "nt" else "0")
    dry_run_env = os.environ.get("TRACKER_DRY_RUN", default_dry_run)
    dry_run = dry_run_env.lower() in ["1", "true", "yes", "on"]

    if tracker_mode == "legacy_orbbec":
        cmd = [tracker_python_path(), "-B", script]
    elif tracker_mode == "rknn_gimbal":
        camera_index = os.environ.get("TRACKER_CAMERA", "/dev/video21")
        camera_backend = os.environ.get("TRACKER_CAMERA_BACKEND", "v4l2")
        camera_fourcc = os.environ.get("TRACKER_CAMERA_FOURCC", "MJPG")
        stream_hz = os.environ.get("TRACKER_STREAM_HZ", "15")
        telemetry_hz = os.environ.get("TRACKER_TELEMETRY_HZ", "10")
        jpeg_quality = os.environ.get("TRACKER_JPEG_QUALITY", "70")
        workers = os.environ.get("TRACKER_RKNN_WORKERS", "3")

        cmd = [
            tracker_python_path(),
            "-B",
            "-u",
            script,
            "--model",
            model_path,
            "--camera",
            camera_index,
            "--backend",
            camera_backend,
            "--fourcc",
            camera_fourcc,
            "--width",
            "640",
            "--height",
            "480",
            "--camera-fps",
            "30",
            "--imgsz",
            "640",
            "--conf",
            "0.55",
            "--workers",
            workers,
            "--server",
            f"http://127.0.0.1:{app_port()}",
            "--port",
            serial_port,
            "--yaw-sign",
            yaw_sign,
            "--pitch-sign",
            pitch_sign,
            "--dead-zone",
            dead_zone,
            "--kp",
            pid_kp,
            "--ki",
            pid_ki,
            "--kd",
            pid_kd,
            "--max-delta",
            max_delta,
            "--pitch-gain",
            pitch_gain,
            "--confirm-frames",
            confirm_frames,
            "--stream-hz",
            stream_hz,
            "--telemetry-hz",
            telemetry_hz,
            "--jpeg-quality",
            jpeg_quality,
        ]
        if dry_run:
            cmd.append("--dry-run")
    elif tracker_mode == "gimbal_vision":
        cmd = [
            tracker_python_path(),
            "-B",
            "-u",
            script,
            "--source",
            camera_source,
            "--model",
            model_path,
            "--openni2-dir",
            openni2_dir,
            "--camera",
            camera_index,
            "--port",
            serial_port,
            "--width",
            "640",
            "--height",
            "480",
            "--imgsz",
            "416",
            "--conf",
            "0.55",
            "--server",
            f"http://127.0.0.1:{app_port()}",
            "--yaw-sign",
            yaw_sign,
            "--pitch-sign",
            pitch_sign,
            "--dead-zone",
            dead_zone,
            "--kp",
            pid_kp,
            "--ki",
            pid_ki,
            "--kd",
            pid_kd,
            "--max-delta",
            max_delta,
            "--pitch-gain",
            pitch_gain,
            "--confirm-frames",
            confirm_frames,
        ]

        if dry_run:
            cmd.append("--dry-run")
    else:
        if os.name == "nt":
            backend = "dshow"
        else:
            backend = "v4l2"

        cmd = [
            tracker_python_path(),
            "-B",
            "-u",
            script,
            "--model",
            model_path,
            "--camera-source",
            camera_source,
            "--camera",
            camera_index,
            "--backend",
            backend,
            "--openni2-dir",
            openni2_dir,
            "--width",
            "640",
            "--height",
            "480",
            "--imgsz",
            "416",
            "--conf",
            "0.55",
            "--stream-hz",
            "20",
            "--telemetry-hz",
            "10",
            "--serial-port",
            serial_port,
        ]

        if dry_run:
            cmd.append("--dry-run")

    creationflags = 0
    preexec_fn = None
    if os.name == "nt":
        creationflags = subprocess.CREATE_NEW_PROCESS_GROUP
    else:
        preexec_fn = os.setsid

    log_file = open(tracker_log_path(), "a", encoding="utf-8", buffering=1)
    log_file.write("\n\n=== tracker start ===\n")
    log_file.write(" ".join(cmd) + "\n")

    tracker_process = subprocess.Popen(
        cmd,
        cwd=os.path.dirname(os.path.abspath(__file__)),
        stdout=log_file,
        stderr=subprocess.STDOUT,
        creationflags=creationflags,
        preexec_fn=preexec_fn,
    )

    return jsonify({"status": "success", "message": "检测任务已启动"})


@app.route("/api/task/stop", methods=["POST"])
def stop_task():
    return jsonify(stop_tracker_process())


@app.route("/api/servo", methods=["POST"])
def control_servo():
    data = request.json or {}
    direction = data.get("direction")

    if direction not in ["left", "right", "up", "down"]:
        return jsonify({"status": "error", "message": "无效的控制指令"}), 400

    socketio.emit("manual_gimbal", {"direction": direction})
    text = {
        "left": "左转",
        "right": "右转",
        "up": "上转",
        "down": "下转",
    }[direction]
    return jsonify({"status": "success", "message": f"已请求云台{text}"})

@socketio.on("connect")
def handle_connect():
    print("客户端已连接")


@socketio.on("rk3588_telemetry")
def handle_rk3588_telemetry(data):
    if isinstance(data, dict) and "target_lat" in data and "target_lng" in data:
        data = {
            **data,
            "lat": data.get("target_lat"),
            "lng": data.get("target_lng"),
            "drone_count": data.get("drone_count", 1),
        }
    emit("update_dashboard", data, broadcast=True)


@socketio.on("video_frame")
def handle_video_frame(frame_data):
    emit("video_frame", frame_data, broadcast=True)


if __name__ == "__main__":
    print("启动 RK3588 无人机检测平台后端...")
    socketio.run(app, host="0.0.0.0", port=app_port(), debug=True, use_reloader=False)


#!/usr/bin/env python3
"""Run calibration against the project's local USB stereo RTSP stream."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[1]
HOST = "127.0.0.1"


def local_stream():
    config = json.loads((ROOT / "config/video.json").read_text())
    video = config["video"]
    if not video.get("enabled", True):
        raise ValueError("config/video.json 已禁用视频")
    stream = next((s for s in video["streams"] if s.get("name") == "stereo_raw"), {})
    if (
        not stream.get("device")
        or stream.get("source")
        or stream.get("output_format") != "h264"
        or (stream.get("width"), stream.get("height")) != (3840, 1080)
        or (stream.get("output_width", 3840), stream.get("output_height", 1080)) != (3840, 1080)
    ):
        raise ValueError("config/video.json 的 stereo_raw 必须是 USB 双目原始 H.264 流（3840×1080）")
    url = urlsplit(stream["url"])
    if url.scheme != "rtsp" or not url.hostname or url.path in ("", "/"):
        raise ValueError("stereo_raw 的 RTSP 地址无效")
    port = url.port if url.port is not None else 8554  # robot-video 默认端口
    return port, {**stream, "url": f"rtsp://{HOST}:{port}{url.path}", "local_jpeg": {"enabled": False}}


def listening(port):
    try:
        with socket.create_connection((HOST, port), timeout=0.2):
            return True
    except OSError:
        return False


def stop(process, wait_seconds):
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=wait_seconds)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def calibrate(output):
    if os.path.lexists(output):
        raise ValueError(f"结果目录已存在，请指定新目录：{output}")
    port, stream = local_stream()
    server = client = None
    with tempfile.TemporaryDirectory(prefix="stereo-usb-rtsp-") as tmp:
        try:
            if listening(port):
                print(f"复用本机 RTSP：{stream['url']}", flush=True)
            else:
                device = Path(stream["device"])
                if not device.is_char_device() or not os.access(device, os.R_OK | os.W_OK):
                    raise ValueError(f"无法访问 USB 双目设备：{device}，请检查连接和设备权限")
                config = Path(tmp) / "video.json"
                config.write_text(json.dumps({"video": {"streams": [stream]}}))
                print(f"启动临时本机 RTSP：{stream['url']}（{device.resolve()}）", flush=True)
                server = subprocess.Popen(
                    [ROOT / "bin/robot-video", config, "--loopback"], start_new_session=True
                )
                deadline = time.monotonic() + 10
                while True:
                    if server.poll() is not None:
                        raise RuntimeError("本机 RTSP 启动失败，请检查上方日志及摄像头是否被占用")
                    if listening(port):
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError("等待本机 RTSP 启动超时")
                    time.sleep(0.1)
            client = subprocess.Popen(
                [ROOT / "bin/stereo-calibrate", stream["url"], output], start_new_session=True
            )
            return client.wait()
        finally:
            stop(client, 5)
            stop(server, 5)


def on_term(_sig, _frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, on_term)
    try:
        result = calibrate(sys.argv[1])
    except KeyboardInterrupt:
        print("标定已取消。", file=sys.stderr)
        result = 130
    except (OSError, ValueError, KeyError, RuntimeError) as err:
        print(f"标定启动失败：{err}", file=sys.stderr)
        result = 1
    sys.exit(result if result >= 0 else 128 - result)

"""Independent desktop video/serial source adapters. No Qt dependencies."""
from dataclasses import dataclass
from pathlib import Path
import sys
import threading
import time
from urllib.parse import urlsplit
import cv2
import numpy as np
import serial


@dataclass(frozen=True)
class SourceSpec:
    kind: str
    address: str
    size: tuple
    stereo: bool = True
    fps: int = 30
    baud: int = 921600
    mjpeg: bool = True

    @property
    def frame_size(self):
        w, h = self.size
        return w * (2 if self.stereo else 1), h

    def __post_init__(self):
        if self.kind not in ("usb", "rtsp", "udp", "serial") or not self.address.strip():
            raise ValueError("请选择视频来源并填写地址、设备或串口")
        if self.kind in ("rtsp", "udp"):
            parsed = urlsplit(self.address)
            if (parsed.scheme not in (("rtsp", "rtsps") if self.kind == "rtsp" else ("udp",))
                or not parsed.hostname or (self.kind == "udp" and not parsed.port)):
                raise ValueError("请输入完整的 RTSP/UDP 地址（UDP 需端口）")


class JpegFramer:
    LIMIT = 32 * 1024 * 1024

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        latest = None
        while self.buffer:
            start = self.buffer.find(b"\xff\xd8")
            if start == -1:
                self.buffer[:] = b"\xff" if self.buffer[-1:] == b"\xff" else b""
                break
            if start:
                del self.buffer[:start]
            end = self.buffer.find(b"\xff\xd9", 2)
            if end == -1:
                if len(self.buffer) > self.LIMIT:
                    self.buffer.clear()
                    raise ValueError("串口 JPEG 数据过长，检查协议或波特率")
                break
            end += 2
            # Some serial transmitters restart a truncated frame at the next
            # SOI. The supported stream is plain JPEG without embedded images.
            restart = self.buffer.rfind(b"\xff\xd8", 2, end)
            if restart != -1:
                del self.buffer[:restart]
                continue
            latest = bytes(self.buffer[:end])
            del self.buffer[:end]
        return latest


class LiveSource:
    """A bounded latest-frame mailbox; callers never wait for network or serial I/O."""
    def __init__(self, spec):
        self.spec = spec
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame = None
        self._error = None
        self._thread = threading.Thread(target=self._run, daemon=True, name="video-reader")

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()

    def join(self, timeout=None):
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def snapshot(self):
        with self._lock:
            return self._frame, self._error, self._thread.is_alive()

    def _publish(self, frame):
        w, h = frame.shape[1], frame.shape[0]
        expect_w, expect_h = self.spec.frame_size
        if (w, h) != (expect_w, expect_h):
            raise ValueError(f"收到 {w}×{h}，设置要求 {expect_w}×{expect_h}。请检查分辨率和单双目模式")
        if frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError("来源未提供可解码的 BGR 图像")
        with self._lock:
            self._frame = time.monotonic(), frame

    def _run(self):
        try:
            if self.spec.kind == "serial":
                self._serial()
            else:
                self._capture()
        except (ValueError, OSError, cv2.error) as exc:
            if not self._stop.is_set():
                with self._lock:
                    self._error = str(exc)

    def _capture(self):
        s = self.spec
        cap = cv2.VideoCapture()
        try:
            if s.kind == "usb":
                addr = s.address.strip()
                device = int(addr) if addr.isdecimal() else addr
                if sys.platform == "win32" and not isinstance(device, int):
                    raise ValueError("Windows USB 相机请填写设备索引，例如 0 或 1；COM 请选串口来源")
                if sys.platform.startswith("linux"):
                    if isinstance(device, str) and not Path(device).exists():
                        raise ValueError("USB 设备节点不存在")
                    cap.open(device, cv2.CAP_V4L2)
                elif sys.platform == "win32":
                    if not cap.open(device, cv2.CAP_DSHOW):
                        cap.open(device, cv2.CAP_MSMF)
                else:
                    cap.open(device)
                if cap.isOpened():
                    if s.mjpeg:
                        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                    w, h = s.frame_size
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                    cap.set(cv2.CAP_PROP_FPS, s.fps)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            else:
                cap.open(s.address, cv2.CAP_FFMPEG, [
                    cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 6000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 4000,
                ])
            if not cap.isOpened():
                raise ValueError("无法打开视频源，请检查地址、USB 权限或摄像头是否被占用")
            last = time.monotonic()
            while not self._stop.is_set():
                ok, frame = cap.read()
                if ok:
                    self._publish(frame)
                    last = time.monotonic()
                elif time.monotonic() - last >= 5:
                    raise ValueError("超过 5 秒没有收到可解码的视频帧")
                else:
                    self._stop.wait(0.03)
        finally:
            cap.release()

    def _serial(self):
        framer = JpegFramer()
        s = self.spec
        with serial.Serial(s.address, s.baud, timeout=0.15) as port:
            last = time.monotonic()
            while not self._stop.is_set():
                data = port.read(min(65536, port.in_waiting + 1))
                jpeg = framer.feed(data) if data else None
                if jpeg:
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if image is not None:
                        self._publish(image)
                        last = time.monotonic()
                if time.monotonic() - last > 15:
                    raise ValueError("串口 15 秒内无有效 JPEG 帧，请检查波特率及设备协议")

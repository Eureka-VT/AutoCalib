"""Qt desktop window. Capture, chessboard detection and fitting do not run on the UI thread."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import subprocess
import sys
import time

import cv2
from PySide6.QtCore import QStandardPaths, Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QProgressBar,
    QPushButton, QScrollArea, QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)
from serial.tools import list_ports

from .calibration import Board, SampleGate, detect, run_and_save
from .parameters import Parameters, Rectifier
from .sources import LiveSource, SourceSpec


def spin(low, high, value):
    w = QSpinBox()
    w.setRange(low, high)
    w.setValue(value)
    return w


def desktop_environment():
    """Prevent the frozen app's private shared libraries from leaking into xdg-open."""
    env = os.environ.copy()
    if getattr(sys, "frozen", False):
        original = env.get("LD_LIBRARY_PATH_ORIG")
        if original:
            env["LD_LIBRARY_PATH"] = original
        else:
            env.pop("LD_LIBRARY_PATH", None)
        bundle = str(getattr(sys, "_MEIPASS", ""))
        for key in ("QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH", "QML2_IMPORT_PATH"):
            if bundle and bundle in env.get(key, ""):
                env.pop(key, None)
    return env


class Window(QMainWindow):
    DETECT_INTERVAL = 0.7

    def __init__(self):
        super().__init__()
        self.setWindowTitle("AutoCalib · 相机标定与校正")
        self.resize(1250, 760)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="calibration")
        self.reader = None
        self.spec = None
        self.stopping = False
        self.closing = False
        self.gate = None
        self.board = None
        self.detection = None
        self.fitting = None
        self.params = None
        self.folder_opener = None
        self.rectifier = None
        self.fresh_frame = False
        self.previous_stamp = 0
        self.attempt = 0
        self.display_points = None
        self.points_at = 0
        self.changed = True
        self.open_corrected = False

        root = QWidget()
        shell = QHBoxLayout(root)
        shell.setContentsMargins(12, 12, 12, 12)
        side = QWidget()
        controls = QVBoxLayout(side)
        controls.setContentsMargins(2, 1, 4, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(side)
        scroll.setFixedWidth(360)
        shell.addWidget(scroll)
        screen = QVBoxLayout()
        shell.addLayout(screen, 1)
        self.setCentralWidget(root)

        header = QLabel("AutoCalib")
        font = header.font()
        font.setPointSize(20)
        font.setBold(True)
        header.setFont(font)
        screen.addWidget(header)
        self.video_info = QLabel("未连接视频源")
        screen.addWidget(self.video_info)
        self.canvas = QLabel("连接视频后将在这里显示画面")
        self.canvas.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.canvas.setMinimumSize(320, 240)
        self.canvas.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.canvas.setStyleSheet("background: #171e27; color: #cfdae8; border-radius: 6px;")
        screen.addWidget(self.canvas, 1)
        self.message = QLabel("选择视频来源和分辨率，然后点击「连接视频」。")
        self.message.setWordWrap(True)
        self.message.setTextFormat(Qt.TextFormat.PlainText)
        screen.addWidget(self.message)
        self.progress = QProgressBar()
        self.progress.setFormat("%v / %m 组")
        self.progress.setValue(0)
        screen.addWidget(self.progress)

        group = QGroupBox("1 · 视频源")
        form = QFormLayout(group)
        controls.addWidget(group)
        self.kind = QComboBox()
        for label, key in (("本地 USB / UVC", "usb"), ("RTSP", "rtsp"),
                           ("UDP 视频（MPEG-TS）", "udp"), ("COM / 串口 JPEG", "serial")):
            self.kind.addItem(label, key)
        self.address = QComboBox()
        self.address.setEditable(True)
        self.address.setMinimumWidth(150)
        self.refresh = QPushButton("刷新")
        self.refresh.clicked.connect(self.refresh_devices)
        self.kind.currentIndexChanged.connect(self.refresh_devices)
        address_row = QHBoxLayout()
        address_row.addWidget(self.address, 1)
        address_row.addWidget(self.refresh)
        self.mode = QComboBox()
        self.mode.addItem("单目", False)
        self.mode.addItem("双目（左右并排 SBS）", True)
        self.mode.setCurrentIndex(1)
        self.width, self.height = spin(160, 8192, 1920), spin(120, 4320, 1080)
        self.fps = spin(1, 120, 30)
        self.mjpeg = QCheckBox("USB 请求 MJPEG")
        self.mjpeg.setChecked(True)
        self.baud = QComboBox()
        self.baud.setEditable(True)
        self.baud.addItems(["115200", "230400", "460800", "921600", "2000000", "3000000"])
        self.baud.setCurrentText("921600")
        self.shape_hint = QLabel()
        self.shape_hint.setWordWrap(True)
        for label, field in (("来源", self.kind), ("地址 / 设备", address_row), ("模式", self.mode),
                             ("宽度 / 眼 (px)", self.width), ("高度 / 眼 (px)", self.height),
                             ("USB 帧率", self.fps), ("USB 格式", self.mjpeg), ("串口波特率", self.baud),
                             ("要求输入", self.shape_hint)):
            form.addRow(label, field)
        self.connect_btn = QPushButton("连接视频")
        self.connect_btn.clicked.connect(self.toggle_source)
        form.addRow(self.connect_btn)
        self.source_inputs = [self.kind, self.address, self.refresh, self.mode, self.width, self.height,
                              self.fps, self.mjpeg, self.baud]
        for signal in (self.mode.currentIndexChanged, self.width.valueChanged, self.height.valueChanged):
            signal.connect(self.show_shape)
        self.refresh_devices()
        self.show_shape()

        group = QGroupBox("2 · 棋盘与自动标定")
        form = QFormLayout(group)
        controls.addWidget(group)
        self.columns, self.rows = spin(4, 31, 9), spin(4, 31, 6)
        self.square = QDoubleSpinBox()
        self.square.setRange(0.1, 1000)
        self.square.setDecimals(2)
        self.square.setValue(30)
        self.count = spin(20, 100, 30)
        self.count.valueChanged.connect(self.progress.setMaximum)
        self.progress.setMaximum(self.count.value())
        documents = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DocumentsLocation)
        self.default_folder = (Path(documents) if documents else Path.home()) / "AutoCalib"
        self.folder = QLineEdit(str(self.default_folder))
        self.browse = QPushButton("选择…")
        self.browse.clicked.connect(self.choose_folder)
        folder_row = QHBoxLayout()
        folder_row.addWidget(self.folder, 1)
        folder_row.addWidget(self.browse)
        self.start_btn = QPushButton("开始自动标定")
        self.start_btn.setDefault(True)
        self.start_btn.clicked.connect(self.toggle_calibration)
        for label, field in (("横向方格数", self.columns), ("纵向方格数", self.rows),
                             ("边长 (mm)", self.square), ("目标样本数", self.count),
                             ("输出目录", folder_row)):
            form.addRow(label, field)
        form.addRow(self.start_btn)
        self.cal_inputs = [self.columns, self.rows, self.square, self.count, self.folder, self.browse]

        group = QGroupBox("3 · 参数与校正")
        form = QFormLayout(group)
        controls.addWidget(group)
        self.param_label = QLabel("还没有参数")
        self.param_label.setWordWrap(True)
        self.param_label.setTextFormat(Qt.TextFormat.PlainText)
        form.addRow(self.param_label)
        self.import_btn, self.export_btn = QPushButton("导入参数…"), QPushButton("导出参数…")
        self.import_btn.clicked.connect(self.load_parameters)
        self.export_btn.clicked.connect(self.export_parameters)
        row = QHBoxLayout()
        row.addWidget(self.import_btn)
        row.addWidget(self.export_btn)
        form.addRow(row)
        self.correct_btn = QPushButton("一键校正预览")
        self.correct_btn.clicked.connect(self.toggle_correction)
        form.addRow(self.correct_btn)
        self.lines = QCheckBox("画水平参考线")
        self.lines.toggled.connect(self.redraw)
        form.addRow(self.lines)
        self.open_dir = QPushButton("打开输出目录")
        self.open_dir.clicked.connect(self.open_output_folder)
        form.addRow(self.open_dir)
        controls.addStretch(1)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(45)
        self.update_buttons()

    def refresh_devices(self, *_):
        kind = self.kind.currentData()
        old = self.address.currentText() if self.address.property("last_kind") == kind else ""
        self.address.setProperty("last_kind", kind)
        self.address.clear()
        self.refresh.setEnabled(kind in ("usb", "serial") and self.reader is None)
        for w in (self.fps, self.mjpeg):
            w.setEnabled(kind == "usb" and self.reader is None)
        self.baud.setEnabled(kind == "serial" and self.reader is None)
        if kind == "usb":
            choices = [str(p) for p in sorted(Path("/dev/v4l/by-id").glob("*video-index0"))]
            preferred = next((p for p in choices if "HS_CAMERA1080" in p), "0")
            self.address.addItems([preferred] + [p for p in ["0", "1", "2", "3", *choices] if p != preferred])
            default = preferred
        elif kind == "serial":
            self.address.addItems([p.device for p in list_ports.comports()])
            default = self.address.currentText() or ("COM3" if sys.platform == "win32" else "/dev/ttyUSB0")
        elif kind == "rtsp":
            default = "rtsp://127.0.0.1:8554/raw"
        else:
            default = "udp://0.0.0.0:5000"
        self.address.setEditText(old or default)

    def show_shape(self, *_):
        multiplier = 2 if self.mode.currentData() else 1
        self.shape_hint.setText(f"{self.width.value() * multiplier} × {self.height.value()} px（不会缩放）")

    def output_directory(self, create=False):
        text = self.folder.text().strip()
        if not text:
            raise ValueError("请先选择一个输出目录")
        path = Path(text).expanduser().absolute()
        if create:
            path.mkdir(parents=True, exist_ok=True)
            self.folder.setText(str(path))
        return path

    def choose_folder(self):
        try:
            path = self.output_directory()
        except (ValueError, RuntimeError):
            path = self.default_folder
        # The default Documents/AutoCalib doesn't exist on first launch.
        # The dialog must start in an existing folder, even before the first run.
        start = next((p for p in (path, *path.parents) if p.is_dir()), Path.home())
        chosen = QFileDialog.getExistingDirectory(
            self, "选择标定结果目录", str(start),
            QFileDialog.Option.ShowDirsOnly | QFileDialog.Option.DontUseNativeDialog,
        )
        if chosen:
            self.folder.setText(chosen)
            self.message.setText(f"标定输出目录：{chosen}")

    def open_output_folder(self):
        if self.folder_opener:
            self.message.setText("正在打开输出目录…")
            return
        try:
            path = self.output_directory(create=True)
            self.launch_file_manager(path)
        except (OSError, ValueError, RuntimeError) as exc:
            self.message.setText(f"无法打开输出目录：{exc}")

    def launch_file_manager(self, path):
        if sys.platform == "win32":
            os.startfile(str(path))
            self.message.setText(f"已打开输出目录：{path}")
        else:
            proc = subprocess.Popen(["xdg-open", str(path)], env=desktop_environment(),
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.folder_opener = proc, path
            self.message.setText(f"正在打开输出目录：{path}")

    def poll_output_folder(self):
        if self.folder_opener:
            proc, path = self.folder_opener
            status = proc.poll()
            if status is not None:
                self.folder_opener = None
                if status == 0:
                    self.message.setText(f"已打开输出目录：{path}")
                else:
                    self.message.setText(f"文件管理器未能打开，请手动打开：{path}（退出码 {status}）")

    def redraw(self, *_):
        self.changed = True

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.changed = True

    def update_buttons(self):
        busy = self.gate is not None or self.fitting is not None
        live = self.reader is not None and not self.stopping and self.fresh_frame
        for w in self.source_inputs:
            w.setEnabled(self.reader is None)
        if self.reader is None:
            kind = self.kind.currentData()
            self.refresh.setEnabled(kind in ("usb", "serial"))
            for w in (self.fps, self.mjpeg):
                w.setEnabled(kind == "usb")
            self.baud.setEnabled(kind == "serial")
        for w in self.cal_inputs:
            w.setEnabled(not busy)
        self.connect_btn.setEnabled(not self.stopping)
        self.connect_btn.setText("正在断开…" if self.stopping else ("断开视频" if self.reader else "连接视频"))
        self.start_btn.setEnabled(live and self.fitting is None)
        self.start_btn.setText("取消采样" if self.gate else "开始自动标定")
        self.import_btn.setEnabled(not busy)
        self.export_btn.setEnabled(self.params is not None)
        self.correct_btn.setEnabled(live and self.params is not None and not busy)
        self.correct_btn.setText("切回原始预览" if self.rectifier else "一键校正预览")

    def toggle_source(self):
        if self.reader:
            self.reader.stop()
            self.stopping = True
            self.gate = None
            self.display_points = None
            self.message.setText("正在关闭视频源…")
        else:
            try:
                self.spec = SourceSpec(
                    self.kind.currentData(), self.address.currentText().strip(),
                    (self.width.value(), self.height.value()), self.mode.currentData(),
                    self.fps.value(), int(self.baud.currentText()) if self.kind.currentData() == "serial" else 921600,
                    self.mjpeg.isChecked(),
                )
                if self.spec.baud <= 0:
                    raise ValueError("波特率必须大于 0")
            except ValueError as exc:
                self.message.setText(str(exc))
                return
            self.reader = LiveSource(self.spec)
            self.reader.start()
            self.previous_stamp = 0
            self.message.setText("正在连接并等待第一帧…")
        self.update_buttons()

    def toggle_calibration(self):
        if self.gate:
            self.gate = self.display_points = None
            self.progress.setValue(0)
            self.message.setText("采样已取消，已有参数不变。")
        else:
            if self.reader is None or not self.fresh_frame:
                return
            try:
                self.capture_directory = self.output_directory(create=True)
            except (OSError, ValueError, RuntimeError) as exc:
                self.message.setText(f"输出目录不可用：{exc}")
                return
            self.rectifier = None
            self.board = Board(self.columns.value(), self.rows.value(), self.square.value())
            self.gate = SampleGate(self.spec.size)
            self.progress.setValue(0)
            self.message.setText(f"寻找 {self.board.corners[0]}×{self.board.corners[1]} 内角点，请固定相机并停稳棋盘。")
        self.redraw()
        self.update_buttons()

    def set_parameters(self, params, label):
        self.params = params
        self.rectifier = None
        self.param_label.setText(f"{'双目' if params.stereo else '单目'} · {params.size[0]}×{params.size[1]} / 眼\n{label}")
        self.redraw()
        self.update_buttons()

    def load_parameters(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入标定参数", "", "参数文件 (*.json *.yml *.yaml)")
        if not path:
            return
        try:
            self.set_parameters(Parameters.load(path), Path(path).name)
            self.message.setText("参数已导入。连接匹配的视频，点击「一键校正预览」。")
        except (OSError, ValueError, TypeError, KeyError, cv2.error) as exc:
            QMessageBox.warning(self, "无法导入参数", str(exc))

    def export_parameters(self):
        formats = {"JSON (*.json)": ".json", "OpenCV YAML (*.yaml)": ".yaml", "Markdown (*.md)": ".md"}
        path, chosen = QFileDialog.getSaveFileName(self, "导出标定参数", "parameters", ";;".join(formats))
        if not path:
            return
        if not Path(path).suffix:
            path += formats[chosen]
        try:
            self.params.save(path)
            self.message.setText(f"已导出：{path}")
        except (OSError, ValueError, cv2.error) as exc:
            QMessageBox.warning(self, "导出失败", str(exc))

    def toggle_correction(self):
        if self.rectifier:
            self.rectifier = None
            self.message.setText("原始预览")
        elif self.params and self.spec:
            try:
                if (self.params.size, self.params.stereo) != (self.spec.size, self.spec.stereo):
                    raise ValueError("参数与当前模式或每眼分辨率不匹配")
                self.rectifier = Rectifier(self.params)
                self.message.setText("实时校正预览 · " + ("去畸变与极线对齐" if self.params.stereo else "去畸变"))
            except (ValueError, cv2.error) as exc:
                self.message.setText(str(exc))
        self.redraw()
        self.update_buttons()

    def poll(self):
        self.poll_output_folder()
        if self.closing:
            if (self.reader and self.reader.snapshot()[2]) or (self.detection and not self.detection[0].done()):
                return
            self.close()
            return
        now = time.monotonic()
        if self.detection and self.detection[0].done():
            future, owner, stamp = self.detection
            self.detection = None
            if self.gate is owner:
                try:
                    points, reason = future.result()
                    state = self.gate.update(points, stamp)
                    self.display_points, self.points_at = points, now
                    self.message.setText(f"{state}  ·  {reason}")
                    self.progress.setValue(len(self.gate.samples))
                    if len(self.gate.samples) >= self.count.value():
                        self.fitting = self.pool.submit(run_and_save, self.gate.samples, self.spec.size,
                                                        self.board, self.spec.stereo, self.capture_directory)
                        self.gate = self.display_points = None
                        self.message.setText("已采足样本，正在标定并用留出帧验证…")
                        self.update_buttons()
                except (ValueError, cv2.error) as exc:
                    self.gate = self.display_points = None
                    self.message.setText(f"棋盘检测失败：{exc}")
                    self.update_buttons()
        if self.fitting and self.fitting.done():
            future, self.fitting = self.fitting, None
            try:
                params, report, directory = future.result()
                self.set_parameters(params, directory.name)
                rms = report.get("holdout_vertical_rms_px", report.get("holdout_reprojection_rms_px"))
                self.message.setText(f"标定通过 · 留出误差 {rms:.3f} px · 已保存：{directory}")
            except (ValueError, cv2.error, OSError) as exc:
                self.message.setText(f"标定未导出参数：{exc}")
            self.changed = True
            self.update_buttons()
        if not self.reader:
            return
        frame_data, error, active = self.reader.snapshot()
        if not active:
            self.reader = self.rectifier = self.gate = self.display_points = None
            self.stopping = self.fresh_frame = False
            self.canvas.setText("未连接视频")
            self.video_info.setText("未连接视频源")
            self.message.setText(error or "视频已关闭。")
            self.update_buttons()
            return
        if not frame_data or self.stopping:
            return
        stamp, frame = frame_data
        if not self.fresh_frame:
            self.fresh_frame = True
            self.message.setText("视频已连接，可以开始标定或导入参数。")
            self.update_buttons()
            if self.open_corrected:
                self.open_corrected = False
                self.toggle_correction()
        if self.gate and not self.detection and stamp - self.attempt >= self.DETECT_INTERVAL:
            self.attempt = stamp
            self.detection = self.pool.submit(detect, frame, self.board, self.spec.stereo), self.gate, stamp
        if stamp == self.previous_stamp and not self.changed:
            return
        self.changed = False
        self.previous_stamp = stamp
        try:
            self.render(frame, now)
        except (ValueError, cv2.error) as exc:
            self.rectifier = None
            self.message.setText(f"无法校正：{exc}")
            self.update_buttons()

    def render(self, frame, now):
        visual = self.rectifier.apply(frame) if self.rectifier else frame
        h, w = visual.shape[:2]
        factor = min(self.canvas.width()/w, self.canvas.height()/h, 1, 1600/w)
        pw, ph = max(1, int(w*factor)), max(1, int(h*factor))
        output = cv2.resize(visual, (pw, ph), interpolation=cv2.INTER_AREA)
        if self.lines.isChecked():
            for idx in range(1, 8):
                cv2.line(output, (0, ph*idx//8), (pw-1, ph*idx//8), (95, 208, 118), 1)
        if self.gate and self.display_points and now - self.points_at < 0.65:
            for eye, corners in enumerate(self.display_points):
                offset = eye * w//2
                for x, y in corners:
                    cv2.circle(output, (int((x+offset)*pw/w), int(y*ph/h)), 3, (90, 254, 136), 1)
        if self.spec.stereo:
            cv2.line(output, (pw//2, 0), (pw//2, ph-1), (128, 128, 128), 1)
        text = f"{'校正' if self.rectifier else '原始'}预览   {w}×{h}   {'双目' if self.spec.stereo else '单目'}"
        if self.video_info.text() != text:
            self.video_info.setText(text)
        image = QImage(output.data, pw, ph, output.strides[0], QImage.Format.Format_BGR888)
        self.canvas.setPixmap(QPixmap.fromImage(image))

    def shutdown(self):
        self.timer.stop()
        if self.reader:
            self.reader.stop()
            self.reader.join(timeout=12)
        self.pool.shutdown(wait=True, cancel_futures=True)

    def closeEvent(self, event):
        if self.fitting and not self.fitting.done():
            QMessageBox.information(self, "正在保存", "请等本次计算和保存完成后再关闭。")
            event.ignore()
            return
        if self.reader:
            self.reader.stop()
        if (self.reader and self.reader.snapshot()[2]) or (self.detection and not self.detection[0].done()):
            self.closing = True
            self.stopping = True
            self.message.setText("正在关闭视频源，请稍候…")
            self.centralWidget().setEnabled(False)
            event.ignore()
            return
        self.shutdown()
        super().closeEvent(event)


def main(argv=None):
    parser = argparse.ArgumentParser(description="AutoCalib portable desktop")
    parser.add_argument("--smoke-test", action="store_true")
    parser.add_argument("--preview-rtsp", metavar="URL")
    parser.add_argument("--parameters", metavar="JSON_OR_YAML")
    args = parser.parse_args(argv)
    cv2.setNumThreads(2)
    app = QApplication([sys.argv[0]])
    app.setApplicationName("AutoCalib")
    window = Window()
    if args.parameters:
        params = Parameters.load(args.parameters)
        window.set_parameters(params, Path(args.parameters).name)
        window.mode.setCurrentIndex(int(params.stereo))
        window.width.setValue(params.size[0])
        window.height.setValue(params.size[1])
    if args.preview_rtsp:
        window.kind.setCurrentIndex(window.kind.findData("rtsp"))
        window.address.setEditText(args.preview_rtsp)
        window.open_corrected = bool(args.parameters)
        QTimer.singleShot(0, window.toggle_source)
    window.show()
    if args.smoke_test:
        QTimer.singleShot(180, window.close)
    try:
        return app.exec()
    finally:
        window.shutdown()

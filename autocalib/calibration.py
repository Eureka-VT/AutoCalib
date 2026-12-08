"""Chessboard tracking, automatic sample gating, and outlier-aware fitting."""
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import math
import cv2
import numpy as np

from .parameters import Camera, Parameters

MIN_TRAINING = 15
MAX_TRAINING_RMS = 2.0
MAX_VERTICAL_RMS = 1.0


@dataclass(frozen=True)
class Board:
    columns: int
    rows: int
    square_mm: float

    def __post_init__(self):
        if not (4 <= self.columns <= 31 and 4 <= self.rows <= 31
                and 0.1 <= self.square_mm <= 1000):
            raise ValueError("棋盘必须为 4–31 格/边，方格边长 0.1–1000 mm")

    @property
    def corners(self):
        return self.columns - 1, self.rows - 1

    def points(self):
        w, h = self.corners
        p = np.zeros((w*h, 3), np.float32)
        p[:, :2] = np.mgrid[:w, :h].T.reshape(-1, 2) * (self.square_mm / 1000)
        return p


def align_right(left, right, board):
    w, _ = board.corners
    scores = []
    for i in (w - 1, len(left) - w):
        a, b = left[i] - left[0], right[i] - right[0]
        norm = np.linalg.norm(a) * np.linalg.norm(b)
        if norm < 1e-6:
            raise ValueError("棋盘角点排列异常")
        scores.append(float(np.dot(a, b) / norm))
    if abs(sum(scores)) < 1:
        raise ValueError("两眼棋盘方向歧义（检查拼接顺序、相机相对方向）")
    return np.ascontiguousarray(right[::-1]) if sum(scores) < 0 else right


def detect_eye(bgr, board):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    scale = min(1, 1280 / gray.shape[1])
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
    found, corners = cv2.findChessboardCornersSB(small, board.corners, cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return None, "找不到完整棋盘"
    corners = corners / scale
    cv2.cornerSubPix(gray, corners, (4, 4), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    if cv2.contourArea(cv2.convexHull(corners)) < 0.012 * gray.size:
        return None, "棋盘太小"
    x, y, w, h = cv2.boundingRect(corners)
    if cv2.Laplacian(gray[y:y+h, x:x+w], cv2.CV_32F).var() < 40:
        return None, "棋盘模糊，请停稳或改善照明"
    return corners.reshape(-1, 2), "OK"


def detect(frame, board, stereo):
    eyes = np.hsplit(frame, 2) if stereo else (frame,)
    observations = [detect_eye(eye, board) for eye in eyes]
    reason = " / ".join(reason for _, reason in observations)
    pts = tuple(p for p, _ in observations)
    if any(p is None for p in pts):
        return None, reason
    if stereo:
        try:
            pts = (pts[0], align_right(*pts, board))
        except ValueError as exc:
            return None, str(exc)
    return pts, reason


def displacement(a, b):
    """Minimum of shared direct/rotated ordering; return mean and worst-eye RMS."""
    deltas = []
    for reverse in (False, True):
        distances = np.asarray([np.linalg.norm(x - (y[::-1] if reverse else y), axis=1) for x, y in zip(a, b)])
        deltas.append((float(distances.mean()), float(np.sqrt((distances**2).mean(axis=1)).max())))
    return min(deltas)


class SampleGate:
    def __init__(self, size):
        self.samples = []
        self.pending = None
        self.min_pose = 0.025 * math.hypot(*size)

    def update(self, points, stamp):
        if points is None:
            self.pending = None
            return "调整棋盘"
        if any(displacement(points, sample)[0] < self.min_pose for sample in self.samples):
            self.pending = None
            return "姿态相似，请改变位置、距离或倾角"
        pending = self.pending
        self.pending = points, stamp
        if pending is None or not 0.35 <= stamp - pending[1] <= 4.0 or displacement(points, pending[0])[1] > 5:
            return "已识别，请将棋盘再停稳一下"
        self.samples.append(points)
        self.pending = None
        return "已采样，可以换姿态"


class QualityError(ValueError):
    def __init__(self, message, report):
        super().__init__(message)
        self.report = report
        report["accepted"] = False
        report["failure_reason"] = message


def rms(a, b):
    return float(np.sqrt(np.mean(np.sum((a.reshape(-1, 2) - b.reshape(-1, 2)) ** 2, axis=1))))


def calibrate(samples, size, board, stereo):
    obj = board.points()
    order = np.random.default_rng(42).permutation(len(samples)).tolist()
    train = [i for j, i in enumerate(order) if j % 5]
    hold = order[::5]
    report = {"accepted": False, "capture_views": len(samples), "holdout_ids": hold,
              "rejected": [], "board_squares": [board.columns, board.rows], "square_mm": board.square_mm}
    if len(train) < MIN_TRAINING or not hold:
        raise QualityError("有效样本不足", report)

    eyes = 2 if stereo else 1
    criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 70, 1e-7)
    while True:
        observations = [[np.ascontiguousarray(samples[i][eye], np.float32) for i in train] for eye in range(eyes)]
        fits = [cv2.calibrateCamera([obj] * len(train), data, size, None, None, criteria=criteria)
                for data in observations]
        errors = []
        for j in range(len(train)):
            errors.append(max(rms(observations[e][j], cv2.projectPoints(obj, rv[j], tv[j], k, d)[0])
                              for e, (_, k, d, rv, tv) in enumerate(fits)))
        worst = int(np.argmax(errors))
        report["training_views"] = len(train)
        report["worst_training_rms_px"] = errors[worst] if math.isfinite(errors[worst]) else None
        if not math.isfinite(errors[worst]):
            raise QualityError("训练重投影误差无效", report)
        if errors[worst] <= MAX_TRAINING_RMS:
            break
        if len(train) == MIN_TRAINING:
            raise QualityError("剔除异常样本后，剩余训练组仍有超过 2 px 的误差", report)
        report["rejected"].append({"id": train.pop(worst), "rms_px": errors[worst]})

    cameras = [Camera(f[1], f[2]) for f in fits]
    report["training_eye_rms_px"] = [float(f[0]) for f in fits]
    if max(report["training_eye_rms_px"]) > MAX_TRAINING_RMS:
        raise QualityError("单目训练误差超过 2 px", report)
    if not stereo:
        c = cameras[0]
        checks = []
        for i in hold:
            pixels = samples[i][0]
            ok, rv, tv = cv2.solvePnP(obj, pixels, c.k, c.d)
            if not ok:
                raise QualityError("无法验证留出棋盘姿态", report)
            checks.append(rms(pixels, cv2.projectPoints(obj, rv, tv, c.k, c.d)[0]))
        score = float(np.sqrt(np.mean(np.square(checks))))
        report["holdout_reprojection_rms_px"] = score if math.isfinite(score) else None
        if not math.isfinite(score) or score > MAX_TRAINING_RMS:
            raise QualityError(f"留出重投影误差 {score:.3f} px，超过 2 px", report)
        params = Parameters(size, c)
    else:
        l, r = cameras
        stereo_rms, _, _, _, _, rot, t, _, _ = cv2.stereoCalibrate(
            [obj] * len(train), observations[0], observations[1], l.k, l.d, r.k, r.d,
            size, flags=cv2.CALIB_FIX_INTRINSIC, criteria=criteria)
        report["stereo_rms_px"] = float(stereo_rms) if math.isfinite(stereo_rms) else None
        if not math.isfinite(stereo_rms) or stereo_rms > MAX_TRAINING_RMS:
            raise QualityError(f"双目训练误差 {stereo_rms:.3f} px，超过 2 px", report)
        try:
            params = Parameters(size, l, r, rot, t)
        except ValueError as exc:
            raise QualityError(str(exc), report) from exc
        ra, rb, pa, pb, *_ = cv2.stereoRectify(l.k, l.d, r.k, r.d, size, rot, t,
                                              flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        if abs(pb[1, 3]) > 1e-6:
            raise QualityError("未得到水平双目极线几何", report)
        residuals = []
        for i in hold:
            a, b = samples[i]
            ya = cv2.undistortPoints(a, l.k, l.d, R=ra, P=pa).reshape(-1, 2)[:, 1]
            yb = cv2.undistortPoints(b, r.k, r.d, R=rb, P=pb).reshape(-1, 2)[:, 1]
            residuals.extend(ya - yb)
        score = float(np.sqrt(np.mean(np.square(residuals))))
        report["holdout_vertical_rms_px"] = score if math.isfinite(score) else None
        if not math.isfinite(score) or score > MAX_VERTICAL_RMS:
            raise QualityError(f"留出纵向误差 {score:.3f} px，超过 1 px", report)
    report["accepted"] = True
    return params, report


def run_and_save(samples, size, board, stereo, directory):
    root = Path(directory).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    result = root / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    try:
        params, report = calibrate(samples, size, board, stereo)
        # Publish the result folder only after all output files were written.
        with TemporaryDirectory(dir=root, prefix=".writing-") as temp:
            stage = Path(temp) / "result"
            stage.mkdir()
            for name in ("parameters.json", "parameters.yaml", "STEREO_CALIBRATION_PARAMETERS.md"):
                params.save(stage / name)
            (stage / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            stage.rename(result)
        return params, report, result
    except QualityError as exc:
        result.mkdir()
        diagnostic = result / "report.json"
        diagnostic.write_text(json.dumps(exc.report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        raise ValueError(f"{exc}。报告：{diagnostic}") from exc

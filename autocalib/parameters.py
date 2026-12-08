"""Portable pinhole calibration I/O and live rectification."""
from dataclasses import dataclass
import json
from pathlib import Path
import cv2
import numpy as np


def matrix(data, shape, name):
    a = np.asarray(data, dtype=np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"{name} 应为有限数值矩阵 {shape}")
    return a


@dataclass
class Camera:
    k: np.ndarray
    d: np.ndarray

    def __post_init__(self):
        self.k = matrix(self.k, (3, 3), "K")
        self.d = np.asarray(self.d, dtype=np.float64).reshape(-1)
        if self.d.size not in (4, 5, 8, 12, 14) or not np.isfinite(self.d).all():
            raise ValueError("不支持该针孔畸变系数 D")
        if min(self.k[0, 0], self.k[1, 1]) <= 0 or not np.allclose(self.k[2], [0, 0, 1]):
            raise ValueError("相机内参 K 无效")

    @classmethod
    def from_dict(cls, value, size):
        if value.get("model", "pinhole") != "pinhole":
            raise ValueError("当前桌面版只支持针孔模型参数")
        if "image_size" in value and tuple(value["image_size"]) != size:
            raise ValueError("左右目参数的分辨率必须一致")
        return cls(value["K"], value["D"])

    def as_dict(self):
        return {"K": self.k.tolist(), "D": self.d.tolist()}


@dataclass
class Parameters:
    size: tuple
    left: Camera
    right: Camera | None = None
    r: np.ndarray | None = None
    t: np.ndarray | None = None
    swap_sides: bool = False

    def __post_init__(self):
        if len(self.size) != 2 or any(type(v) is not int or not 2 <= v <= 8192 for v in self.size):
            raise ValueError("image_size 应为 [宽, 高]（每眼像素）")
        if not isinstance(self.swap_sides, bool):
            raise ValueError("swap_sides 应为布尔值")
        if self.stereo:
            self.r = matrix(self.r, (3, 3), "R")
            self.t = matrix(np.asarray(self.t).reshape(-1), (3,), "T")
            baseline = np.linalg.norm(self.t)
            if not np.allclose(self.r @ self.r.T, np.eye(3), atol=1e-5) or abs(np.linalg.det(self.r) - 1) > 1e-5:
                raise ValueError("R 不是有效的旋转矩阵")
            if not 0.001 <= baseline <= 2 or abs(self.t[0]) < 0.9 * baseline:
                raise ValueError("当前只支持米制、近水平安装的双目外参")
        elif self.r is not None or self.t is not None or self.swap_sides:
            raise ValueError("单目参数不应包含双目 R/T 或左右交换标记")

    @property
    def stereo(self):
        return self.right is not None

    def to_dict(self):
        d = {
            "schema": "autocalib/1",
            "model": "pinhole",
            "mode": "stereo" if self.stereo else "mono",
            "image_size": list(self.size),
            "left_camera": self.left.as_dict(),
        }
        if self.stereo:
            d.update(
                units="m", convention="X_right = R_left_to_right * X_left + T_left_to_right_m",
                swap_sides=self.swap_sides, right_camera=self.right.as_dict(),
                R_left_to_right=self.r.tolist(), T_left_to_right_m=self.t.tolist(),
                baseline_m=float(np.linalg.norm(self.t)),
            )
        return d

    @classmethod
    def from_dict(cls, d):
        if d.get("model", "pinhole") != "pinhole" or d.get("schema", "autocalib/1") != "autocalib/1":
            raise ValueError("不支持的参数格式或镜头模型")
        size = tuple(d["image_size"])
        left = Camera.from_dict(d.get("left_camera", d), size)
        has_right = "right_camera" in d
        if d.get("mode", "stereo" if has_right else "mono") != ("stereo" if has_right else "mono"):
            raise ValueError("标定模式与参数内容不一致")
        if not has_right:
            if "R_left_to_right" in d or "T_left_to_right_m" in d:
                raise ValueError("双目参数缺少右目 K/D")
            return cls(size, left)
        if d.get("units") != "m":
            raise ValueError("双目 T 必须明确为米（units=m）")
        return cls(size, left, Camera.from_dict(d["right_camera"], size),
                   d["R_left_to_right"], d["T_left_to_right_m"], d.get("swap_sides", False))

    @classmethod
    def load(cls, path):
        path = Path(path)
        if path.suffix.lower() == ".json":
            return cls.from_dict(json.loads(path.read_text(encoding="utf-8")))
        if path.suffix.lower() not in (".yml", ".yaml"):
            raise ValueError("可导入 AutoCalib JSON 或 OpenCV YAML")
        # In-memory FileStorage keeps non-ASCII filenames working on Windows.
        fs = cv2.FileStorage(path.read_text(encoding="utf-8"), cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)
        try:
            if (not fs.isOpened() or fs.getNode("schema").string() != "autocalib/1"
                or fs.getNode("model").string() != "pinhole"):
                raise ValueError("YAML 需由 AutoCalib 导出，且镜头模型为 pinhole")
            mode = fs.getNode("mode").string()
            if mode not in ("mono", "stereo"):
                raise ValueError("YAML 缺少有效的 mode")
            size = (int(fs.getNode("image_width").real()), int(fs.getNode("image_height").real()))
            left = Camera(fs.getNode("K_left").mat(), fs.getNode("D_left").mat())
            if mode == "mono":
                return cls(size, left)
            if fs.getNode("units").string() != "m":
                raise ValueError("YAML 的平移单位必须为 m")
            swap = fs.getNode("swap_sides").real()
            if swap not in (0, 1):
                raise ValueError("YAML 的 swap_sides 必须为 0 或 1")
            right = Camera(fs.getNode("K_right").mat(), fs.getNode("D_right").mat())
            return cls(size, left, right, fs.getNode("R_left_to_right").mat(),
                       fs.getNode("T_left_to_right_m").mat(), bool(swap))
        finally:
            fs.release()

    def save(self, path):
        path = Path(path)
        ext = path.suffix.lower()
        if ext == ".json":
            text = json.dumps(self.to_dict(), ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        elif ext in (".yaml", ".yml"):
            fs = cv2.FileStorage("parameters.yml", cv2.FILE_STORAGE_WRITE | cv2.FILE_STORAGE_MEMORY)
            fs.write("schema", "autocalib/1")
            fs.write("mode", "stereo" if self.stereo else "mono")
            fs.write("model", "pinhole")
            fs.write("image_width", self.size[0])
            fs.write("image_height", self.size[1])
            fs.write("K_left", self.left.k)
            fs.write("D_left", self.left.d.reshape(1, -1))
            if self.stereo:
                fs.write("units", "m")
                fs.write("swap_sides", int(self.swap_sides))
                fs.write("K_right", self.right.k)
                fs.write("D_right", self.right.d.reshape(1, -1))
                fs.write("R_left_to_right", self.r)
                fs.write("T_left_to_right_m", self.t.reshape(3, 1))
            text = fs.releaseAndGetString()
        elif ext == ".md":
            text = self.markdown()
        else:
            raise ValueError("请选择 .json、.yml 或 .md")
        path.write_text(text, encoding="utf-8")

    def markdown(self):
        lines = ["# 相机标定参数", "", f"分辨率（每眼）：{self.size[0]} × {self.size[1]} px｜针孔模型", ""]
        cameras = [("左目" if self.stereo else "相机", self.left)]
        if self.stereo:
            cameras.append(("右目", self.right))
        for name, cam in cameras:
            lines += [f"## {name}", "", "K（px）：", "```text",
                      *[", ".join(f"{x:.14g}" for x in row) for row in cam.k], "```",
                      "D（OpenCV 系数顺序，前五项为 k1, k2, p1, p2, k3）：",
                      f"`[{', '.join(f'{x:.14g}' for x in cam.d)}]`", ""]
        if self.stereo:
            lines += ["## 双目外参", "", "`X_right = R × X_left + T`", "", "R：", "```text",
                      *[", ".join(f"{x:.14g}" for x in row) for row in self.r], "```",
                      f"T（m）：`[{', '.join(f'{x:.14g}' for x in self.t)}]`",
                      f"基线（mm）：{np.linalg.norm(self.t) * 1000:.8f}",
                      f"输入拼接槽位交换（swap_sides）：{str(self.swap_sides).lower()}", ""]
        return "\n".join(lines)


class Rectifier:
    """Uses K/D and, for SBS stereo, the full R/T; never resizes input."""
    def __init__(self, params):
        self.params = params
        l, r, size = params.left, params.right, params.size
        if r is None:
            p, _ = cv2.getOptimalNewCameraMatrix(l.k, l.d, size, 0, size)
            maps = [cv2.initUndistortRectifyMap(l.k, l.d, None, p, size, cv2.CV_16SC2)]
        else:
            a, b, p, q, *_ = cv2.stereoRectify(l.k, l.d, r.k, r.d, size, params.r, params.t,
                                               flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
            if abs(q[1, 3]) > 1e-6:
                raise ValueError("不支持垂直排列的双目")
            maps = [cv2.initUndistortRectifyMap(c.k, c.d, rot, proj, size, cv2.CV_16SC2)
                    for c, rot, proj in ((l, a, p), (r, b, q))]
        self.maps = maps[::-1] if params.swap_sides else maps

    def apply(self, image):
        width, height = self.params.size
        if image.shape[:2] != (height, width * len(self.maps)):
            raise ValueError("实时视频分辨率与标定参数不匹配")
        corrected = [cv2.remap(image[:, i*width:(i+1)*width], a, b, cv2.INTER_LINEAR)
                     for i, (a, b) in enumerate(self.maps)]
        return np.hstack(corrected) if len(corrected) == 2 else corrected[0]

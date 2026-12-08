import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from autocalib.calibration import Board, SampleGate, calibrate, detect, run_and_save
from autocalib.parameters import Parameters, Rectifier
from autocalib.sources import JpegFramer, SourceSpec

SIZE = (1280, 720)
BOARD = Board(9, 6, 30)


def synthetic(stereo):
    k = np.array([[910, 0, 653], [0, 905, 365], [0, 0, 1]], dtype=float)
    d = np.array([-.1, .02, .0007, -.0009, 0])
    out = []
    for i in range(32):
        rv = np.array([.36*np.sin(i*.8), .31*np.cos(i*.6), .17*np.sin(i)])
        tv = np.array([-.2+.06*(i%6), -.13+.04*(i%5), .67+.07*(i%8)])
        left = cv2.projectPoints(BOARD.points(), rv, tv, k, d)[0].reshape(-1, 2)
        if stereo:
            right = cv2.projectPoints(BOARD.points(), rv, tv - [.06, 0, 0], k, d)[0].reshape(-1, 2)
            out.append((left, right))
        else:
            out.append((left,))
    return out


class DesktopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(2)

    def test_detect_both_layouts(self):
        frame = np.full((600, 800, 3), 240, np.uint8)
        for y in range(6):
            for x in range(9):
                frame[90+y*60:150+y*60, 110+x*60:170+x*60] = 20 if (x+y)%2 == 0 else 244
        one, _ = detect(frame, BOARD, False)
        both, _ = detect(np.hstack((frame, frame)), BOARD, True)
        self.assertEqual(one[0].shape, (40, 2))
        self.assertEqual(len(both), 2)
        np.testing.assert_allclose(*both)

    def test_stability_keeps_new_poses(self):
        points = synthetic(False)[0]
        gate = SampleGate(SIZE)
        gate.update(points, 1.0)
        gate.update(tuple(p + 8 for p in points), 1.8)
        self.assertEqual(len(gate.samples), 0)
        gate.update(tuple((p + 10)[::-1] for p in points), 2.5)
        self.assertEqual(len(gate.samples), 1)
        self.assertIn("姿态相似", gate.update(points, 3.0))

    def test_mono_and_stereo_fits(self):
        mono, score = calibrate(synthetic(False), SIZE, BOARD, False)
        self.assertFalse(mono.stereo)
        self.assertLess(score["holdout_reprojection_rms_px"], 0.001)
        self.assertAlmostEqual(mono.left.k[0, 0], 910, places=2)
        stereo, score = calibrate(synthetic(True), SIZE, BOARD, True)
        self.assertAlmostEqual(np.linalg.norm(stereo.t), .06, places=4)
        self.assertLess(score["holdout_vertical_rms_px"], .001)
        img = np.zeros((720, 2560, 3), np.uint8)
        rect = Rectifier(stereo)
        self.assertEqual(rect.apply(img).shape, img.shape)
        with self.assertRaises(ValueError):
            rect.apply(img[:, :1280])

    def test_auto_save_and_import_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp) / "中文标定"
            params, score, session = run_and_save(synthetic(True), SIZE, BOARD, True, directory)
            self.assertTrue(score["accepted"])
            for name in ("parameters.json", "parameters.yaml"):
                loaded = Parameters.load(session / name)
                self.assertEqual(loaded.size, params.size)
                np.testing.assert_allclose(loaded.left.k, params.left.k)
                np.testing.assert_allclose(loaded.t, params.t)
            self.assertTrue((session / "STEREO_CALIBRATION_PARAMETERS.md").is_file())
            self.assertTrue(json.loads((session / "report.json").read_text())["accepted"])

    def test_import_existing_cli(self):
        root = Path(__file__).resolve().parents[1]
        directory = root / "config/calibration/usb_20261208_112508"
        self.assertTrue(Parameters.load(directory / "extrinsics.json").stereo)
        self.assertFalse(Parameters.load(directory / "front_left.json").stereo)

    def test_serial_framing_and_source_geometry(self):
        f = JpegFramer()
        self.assertIsNone(f.feed(b"text\xff"))
        self.assertIsNone(f.feed(b"\xd8part"))
        self.assertEqual(f.feed(b"ial\xff\xd9"), b"\xff\xd8partial\xff\xd9")
        self.assertEqual(f.feed(b"\xff\xd8truncated\xff\xd8ok\xff\xd9"), b"\xff\xd8ok\xff\xd9")
        self.assertEqual(SourceSpec("udp", "udp://0.0.0.0:5000", (1920,1080)).frame_size, (3840,1080))
        with self.assertRaises(ValueError):
            SourceSpec("rtsp", "file:///tmp/video", SIZE)


if __name__ == "__main__":
    unittest.main()

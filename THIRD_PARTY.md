# Third-party components in portable builds

The application uses third-party libraries as shared modules. Their individual terms apply to those components, not as a license grant for AutoCalib. See the copies of wheel notices included in the third-party directory and the following upstream projects for source and license texts:

- Python — [PSF license and source](https://www.python.org/downloads/source/).
- PySide6 / Shiboken and Qt — [Qt for Python source and license](https://code.qt.io/cgit/pyside/pyside-setup.git/), [Qt 6 module sources](https://code.qt.io/cgit/qt/), and [LGPLv3](https://www.gnu.org/licenses/lgpl-3.0.html) for the applicable LGPL shared libraries. The Linux and Windows bundles keep Qt libraries separate from the app executable.
- OpenCV / opencv-python-headless — [OpenCV source](https://github.com/opencv/opencv), [wheel sources and third-party notices](https://github.com/opencv/opencv-python). The OpenCV wheel includes FFmpeg video I/O; see its LICENSE-3RD-PARTY notice and the [FFmpeg source](https://ffmpeg.org/download.html).
- NumPy — [NumPy source and license](https://github.com/numpy/numpy).
- pySerial — [pySerial source and license](https://github.com/pyserial/pyserial).
- PyInstaller bootloader — [PyInstaller license and bootloader exception](https://pyinstaller.org/en/stable/license.html).
- libxcb-cursor (Ubuntu build) — see the included Ubuntu package copyright notice.

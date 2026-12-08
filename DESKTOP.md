# AutoCalib 桌面版

## 免安装运行

| 平台 | 压缩包 | 解压后运行 |
|---|---|---|
| Ubuntu 22.04+ x86-64 桌面 | `AutoCalib-ubuntu-x86_64.tar.gz` | `AutoCalib/AutoCalib` |
| Windows 10/11 x64 | `AutoCalib-windows-x86_64.zip` | `AutoCalib\AutoCalib.exe` |

请**完整解压**，不要单独移动可执行文件，也不要从压缩包内直接运行。应用不要求另外安装 Python、OpenCV 或 Qt；操作系统仍须能访问相机驱动、串口和图形桌面。配置和标定结果可保存在任意可写目录。

## 使用流程

1. **连接视频**：选择来源、单目或双目，以及每眼的分辨率。双目模式读一条左右并排（SBS）视频，例如每眼 1920×1080 时输入必须是 3840×1080。标定不会静默缩放原始视频。两个独立视频源不做软件同步或拼接。
2. **自动标定**：填方格数、单格边长（mm）、样本数和结果目录。6×9 方格对应 5×8 内角点。固定相机，移动和倾斜棋盘，停稳后自动采样；看到“已采样”再换姿态。程序会自动拟合并做留出验证，通过后保存参数。
3. **校正预览**：使用刚完成的参数，或点击“导入参数”选择 JSON/YAML，然后点击“一键校正预览”。单目做去畸变，双目做去畸变和极线对齐；可打开水平参考线检查。参数必须对应实际相机、单双目模式、分辨率和左右槽位。
4. **导出**：通过后的目录包含 `parameters.json`、`parameters.yaml`、`STEREO_CALIBRATION_PARAMETERS.md` 及 `report.json`。也可在窗口中另存为 JSON、OpenCV YAML 或 Markdown。支持导入桌面版导出的 JSON/YAML，也支持本工程命令行版的双目 `extrinsics.json` 和单眼 JSON。Markdown 仅用于查看。

模型为针孔。双目外参使用 `X_right = R × X_left + T`，T 的单位为米。单目没有左右相机之间的 R/T，不导出虚构的双目外参。通过校验不等于测距精度验收。

### 支持的视频来源

| 来源 | 示例 | 说明 |
|---|---|---|
| USB / UVC | Windows：`0`、`1`；Ubuntu：`/dev/video2` 或 `/dev/v4l/by-id/…` | 可指定 USB 帧率；UVC 优先尝试 MJPEG，可手动取消该选项。若摄像头正被其他程序占用，请停止占用程序或改拉其 RTSP。 |
| RTSP | `rtsp://127.0.0.1:8554/raw` | 支持 FFmpeg 可解码的 RTSP 视频；标定时必须拉原始流、不要拉 /rectified。 |
| UDP | `udp://0.0.0.0:5000` | 接收 UDP MPEG-TS（例如 H.264）。发送端目标 IP 填本机地址；无 SDP 的裸 RTP、厂商私有包不在支持范围。 |
| COM / 串口 | Windows：`COM3`；Ubuntu：`/dev/ttyUSB0` | 选择设备真实波特率。只接收按 JPEG SOI/EOI 边界连续发出的完整 JPEG/MJPEG 帧，不发送设备指令，不支持厂商私有串口协议。串口带宽有限，建议从低分辨率和低帧率开始。 |

## 从源码运行与打包

用 Python 3.10/3.11 运行源码，在**目标操作系统**下执行：

```bash
python -m pip install -r requirements-package.txt
python desktop.py
python -m unittest discover -s tests -v
python scripts/package_desktop.py
```

Ubuntu 使用 `python3` 或虚拟环境里的 `python`；Windows 可用 `py -3.11`。打包结果位于 `dist/`。Ubuntu 打包需要 binutils（已有工程依赖可复用）；构建脚本会补齐 Qt X11 所需的 `libxcb-cursor.so.0`（不用安装该 deb 到系统）。不同操作系统的程序包不能互用。

可在 GitHub Actions 手动运行 **Portable desktop packages**，从 Artifacts 下载 Windows 和 Ubuntu 的原生包；`gui-v*` 标签也会触发构建。桌面版的校正显示不会改写原先 C++ RTSP 服务的配置。

命令行快捷预览示例（可执行文件也接受同样参数）：

```bash
python desktop.py --preview-rtsp rtsp://127.0.0.1:8554/raw \
  --parameters config/calibration/usb_20261208_112508/extrinsics.json
```

# AutoCalib

USB 双目摄像头的一键标定、实时预览和 RTSP 极线校正。输入为未校正的左右并排画面，3840×1080（单眼 1920×1080）；默认使用 9×6 方格、单格 30 mm 的棋盘。

## 桌面版（Windows / Ubuntu）

免安装包提供单双目切换、分辨率、USB / RTSP / UDP / COM 视频输入、棋盘规格设置、自动标定、参数导入导出与一键校正预览。解压后运行应用；详见[桌面版使用与打包说明](DESKTOP.md)。

## 命令行版：安装与构建

在 Ubuntu 22.04 上可使用系统开发包：

```bash
sudo apt update
sudo apt install build-essential pkg-config python3 python3-gi gir1.2-gstreamer-1.0 \
  libopencv-dev libjsoncpp-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  libgstrtspserver-1.0-dev gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav
./build.sh
```

已有工程本地依赖时，构建脚本会复用 `deps/root/`。`deps/packages.txt` 保留了之前 Ubuntu 22.04 amd64 的依赖快照；通常优先用当前系统包，旧版本的软件源 URL 可能已经失效。

## 一键标定

1. 插上 USB 双目。若不是预设设备，在 `config/video.json` 中修改 `stereo_raw.device`，优先使用 `/dev/v4l/by-id/` 下对应的视频采集节点。
2. 运行 `./calibrate.sh`。将相机固定，移动、倾斜并停稳棋盘，看到 `ACCEPTED` 再换姿势。
3. 通过校验后，程序将左右内参、畸变、外参和基线写入本次结果目录的 `STEREO_CALIBRATION_PARAMETERS.md`，同时保存 JSON。

默认拉取 `rtsp://127.0.0.1:8554/raw`。如果本机视频服务未启动，脚本会启动一个仅监听回环地址的临时服务。更多用法见[标定说明](CALIBRATION.md)。

## 查看校正后的实时视频

```bash
./service.sh start     # 可用 ./run.sh 前台运行代替，不要同时启动
./view.sh rectified    # 打开校正预览
./service.sh stop      # 停止 RTSP 服务
```

| 视频 | 本机 RTSP 地址 |
|---|---|
| 原始双目 | `rtsp://127.0.0.1:8554/raw` |
| 左右去畸变与中央测距叠加 | `rtsp://127.0.0.1:8554/undistorted` |
| 去畸变＋双目极线校正，无测距叠加 | `rtsp://127.0.0.1:8554/rectified` |

从局域网其他设备访问时，将地址中的 `127.0.0.1` 换成视频主机的 IP，建议播放器用 RTSP/TCP。后台视频服务默认监听所有网卡、没有鉴权，请只在可信网络使用；不需要跨机访问时可运行 `./run.sh --loopback`。

`/rectified` 使用[本机 USB 双目标定参数](STEREO_CALIBRATION_PARAMETERS.md)，配置指向 `config/calibration/usb_20261208_112508/`。如对其他相机重新标定，在 `stereo_rectified.calibration` 同时更新左目、右目和外参路径。标定不会自动覆盖在用配置。

如桌面自动渲染器不出画面，X11/Xwayland 下可运行 `GST_PLUGIN_FEATURE_RANK=ximagesink:2000 ./view.sh rectified`。静态截图可用 `source scripts/env.sh && python3 scripts/snapshot.py rectified`。

## 验证

```bash
source scripts/env.sh
bin/stereo-calibrate --self-test "$(mktemp -d)"
bin/stereo-test config/calibration/stereo
bin/stereo-center-test
bin/stereo-async-range-test "$PWD/config/video.json"
```

校验通过不等于实物测距精度验收。原有测距流使用独立参考标定；新极线校正流不叠加测距。版本库不包含本机日志、视频截图、标定帧或编译产物。

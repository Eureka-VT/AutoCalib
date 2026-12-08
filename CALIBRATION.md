# RTSP 双目一键标定

```bash
cd AutoCalib
./calibrate.sh
```

默认拉取本机 USB 双目的原始流 `rtsp://127.0.0.1:8554/raw`。设备、端口和挂载路径来自 `config/video.json` 的 `stereo_raw`（当前设备是 HS CAMERA1080 的 USB by-id）。已有本机视频服务时直接复用，否则临时启动只监听回环地址的原始流服务，退出标定后自动停止；不启动飞控或遥测。

使用 **9×6 个方格、8×5 内角点、单格 30 mm**。6×9 是方格数，不是内角点数。支持旋转放置标定板。输入必须是未经去畸变/极线校正的左右并排原始 H.264 流，3840×1080；每眼 1920×1080。固定使用与现有测距模块兼容的 pinhole 五参数畸变模型，不自动识别鱼眼模型。

可指定一个尚不存在的结果目录，也可显式使用其他原始 RTSP 流：

```bash
./calibrate.sh usb logs/my_usb_calibration
./calibrate.sh rtsp://camera-host:8554/raw logs/my_calibration
```

## 实时标定预览

在本机图形桌面终端运行 `./calibrate.sh`，会自动打开可调整大小的左右双目预览窗口：

- 实时画面按显示尺寸缩小，标定仍使用原始分辨率角点；只建立一个 RTSP 连接。
- 下方显示 `Accepted N / 30` 进度和左右眼独立的检测/拒绝原因。
- 彩色角点短暂叠加最近一次检测结果（异步检测，移动时可能与当前帧有轻微错位；停稳后观察）。
- 九宫格用于规划画面覆盖；黄色圆点表示已保存样本的棋盘中心，不是完整姿态覆盖或精度保证。
- 角点检测在后台进行，预览继续刷新；按 Q、Esc、Ctrl+C 或关闭窗口取消采集。
- 无图形桌面时自动关闭预览。也可 `STEREO_CALIBRATION_HEADLESS=1 ./calibrate.sh` 明确禁用预览。

窗口内使用英文提示以避免 OpenCV 默认字体无法显示中文：`OK` 表示该眼通过，`Full 8x5 corner grid not found` 为未检测到完整角点，`Board too small` 为棋盘太小，`Blurred` 为清晰度不足，`Similar pose` 为姿态重复，`Hold camera and board still` 表示等待相机与棋盘停稳。

## 采集操作

- 优先将双目相机固定在桌面或支架上；在共同视野中移动平整、尺寸准确的标定板。
- 完整棋盘应同时出现在两眼，建议占每眼画面的约 1/4～1/2，避免反光和运动模糊。
- 覆盖中央、四周、不同距离，以及绕水平/竖直轴的倾斜姿态。不要只正对镜头平移。
- 每个姿态停稳约 2–3 秒，看到 `ACCEPTED` 后再移动到下一姿态。新姿态须两次连续检测的每眼角点位移 RMS 均不超过 5 px 才会入样；相似、过小、模糊或检测不全的帧自动跳过。
- 收满 30 组后自动开始计算，无需按键。最多等待 10 分钟；Ctrl+C 取消，不导出参数。计算可能需要数十秒至数分钟。
- `SUCCESS` 才代表参数导出完成；失败会返回非零退出码，保留已采样数据和可用诊断，不覆盖旧标定。

## 文件

默认保存到 `logs/calibration/北京时间_进程号/`，启动时会打印完整路径。

| 文件 | 内容 |
|---|---|
| `STEREO_CALIBRATION_PARAMETERS.md` | 简洁参数表：左右目内参、畸变系数、R、T 和基线（成功时） |
| `front_left.json` | 拼接画面左半边的 K、D、图像尺寸、模型 |
| `front_right.json` | 拼接画面右半边的 K、D、图像尺寸、模型 |
| `extrinsics.json` | 左到右的 R、T（米）、基线、对应 K/D、验证摘要 |
| `rectification.json` | R1、R2、P1、P2、Q、E、F |
| `report.json` | 训练/独立留出误差、是否通过阈值、剔除帧 |
| `rectified_check.jpg` | 留出帧极线校正图及水平参考线（成功时） |
| `observations.json`、`samples/` | 采集角点和原始双目 JPEG 帧，便于追溯 |

D 顺序为 `[k1,k2,p1,p2,k3]`。外参约定：`X_right = R_left_to_right * X_left + T_left_to_right_m`。left/right 是拼接槽位，不保证与相机物理左右标签一致；不会擅自交换画面。

约 20% 帧作为留出集，不参与内参或双目外参求解。训练帧单目 RMS 超过 2 px 时，每次只剔除误差最大的一组再重算，避免一次误删多组。最少保留 15 个训练组；若仍有超标训练组，则失败并在 `report.json` 记录剔除详情。单目/双目训练 RMS 要求不超过 2 px，留出极线纵向 RMS 不超过 1 px；基线和水平方向也做合理性检查。阈值通过不是测距精度证明，重复或仅正面姿态仍可能导致病态结果，必须检查样本覆盖和实物距离。严重广角/鱼眼若模型不合适，应另做模型评估，而非放宽阈值。

当前仅支持近水平、两眼相对旋转较小的双目；通过棋盘两个网格轴在左右图中的相对方向，统一棋盘 180° 角点编号，避免分别按横坐标排序在棋盘接近竖直时发生单眼翻转。若双目大角度相对旋转，应使用带唯一方向标记的标定板或专门的对应点消歧。

不会自动修改 `config/video.json`，也不会替换 `config/calibration/stereo/`。验收后才可把视频配置中的左右内参及外参路径一起指向新结果；原有视频主程序依然从 USB 采集，本工具不会将其输入改成远端 RTSP。用于水下时应在实际光学窗口及介质条件下另行标定、验证。

## 构建与自测

入口首次运行或源文件更新时自动调用项目原有 `build.sh`，可使用系统开发库或已有的 `deps/root`，无需 Python OpenCV 或 pip 安装。若 USB 设备无法访问，请检查 USB 连接及当前用户的摄像头权限；若被其他程序占用，先关闭占用程序，或直接复用项目已启动的原始流。

```bash
./build.sh 'stereo_calibrate.cpp stereo-calibrate'
source scripts/env.sh
bin/stereo-calibrate --self-test /tmp/stereo-calibration-check
```

自测覆盖棋盘检测、过小棋盘拒绝、停稳采样检查、合成几何内外参求解、独立留出验证、已知 60 mm 基线恢复和 JSON 输出，不替代实机移动标定板验收。

## 已采集数据离线重算

无需重连 RTSP，也不需要重新移动棋盘。保留原目录不变，将新结果写入一个不存在的目录：

```bash
source scripts/env.sh
bin/stereo-calibrate --recalibrate \
  logs/calibration/your_capture_run \
  logs/calibration/my_recomputed_result
```

读取 `observations.json` 和 `samples/`，校正左右角点编号方向，再重新进行内外参拟合及同样的独立留出验证；不会放宽质量阈值。`report.json` 中的 `right_corner_reversed_ids` 记录修正过的样本编号，`recalibration_source.json` 记录来源。至少需要 20 组，剔除后训练数据仍需满足原有最小数量要求。

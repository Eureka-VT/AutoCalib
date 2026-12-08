#!/usr/bin/env bash
# Raw SBS H.264 RTSP, 9x6 squares, 30 mm square side.
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh

URL="${1:-usb}"
OUT="${2:-$PWD/logs/calibration/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)_$$}"
if (( $# > 2 )) || [[ "$URL" == --help || "$URL" == -h ]]; then
    echo "用法：./calibrate.sh [usb|RTSP_URL [新结果目录]]"
    if (( $# > 2 )); then exit 2; fi
    exit 0
fi
targets=()
if [[ ! -x bin/stereo-calibrate || src/video/stereo_calibrate.cpp -nt bin/stereo-calibrate || build.sh -nt bin/stereo-calibrate ]]; then
    targets+=('stereo_calibrate.cpp stereo-calibrate')
fi
if [[ "$URL" == usb && ( ! -x bin/robot-video || src/video/main.cpp -nt bin/robot-video || build.sh -nt bin/robot-video ) ]]; then
    targets+=('main.cpp robot-video')
fi
if (( ${#targets[@]} )); then ./build.sh "${targets[@]}"; fi

printf '标定结果目录：%s\n棋盘：9×6 方格，单格 30 mm；固定相机，移动并倾斜标定板；每个姿态停稳等采样，共 30 组。\n预览：左右眼实时画面、角点、采集进度；Q / ESC 或关闭窗口取消。\n' "$OUT"
if [[ "$URL" == usb ]]; then
    exec python3 scripts/calibrate_usb.py "$OUT"
fi
exec bin/stereo-calibrate "$URL" "$OUT"

#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh

common=(-std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic)
sysroot=()
gst_modules=(gstreamer-1.0 gstreamer-app-1.0 gstreamer-rtsp-server-1.0 jsoncpp)
if [[ -d "$DEPS/include/opencv4" ]]; then
    python3 scripts/prepare_deps.py
    export PKG_CONFIG_PATH="$DEPS/lib/x86_64-linux-gnu/pkgconfig:$DEPS/share/pkgconfig"
    export PKG_CONFIG_SYSROOT_DIR="$STEREO_ROOT/deps/root"
    common+=(--sysroot="$PKG_CONFIG_SYSROOT_DIR" -I"$DEPS/include/opencv4")
    sysroot=(-B"$DEPS/lib/x86_64-linux-gnu/" -Wl,-rpath-link,"$DEPS/lib"
             -L"$DEPS/lib/x86_64-linux-gnu" -Wl,-rpath-link,"$DEPS/lib/x86_64-linux-gnu")
else
    if ! pkg-config --exists "${gst_modules[@]}" opencv4; then
        echo 'Missing OpenCV/GStreamer/JsonCpp development packages; see README.md.' >&2
        exit 1
    fi
    read -r -a opencv_includes <<< "$(pkg-config --cflags opencv4)"
    common+=("${opencv_includes[@]}")
fi
read -r -a flags <<< "$(pkg-config --cflags "${gst_modules[@]}")"
read -r -a libs <<< "$(pkg-config --libs "${gst_modules[@]}")"
link=(-lopencv_calib3d -lopencv_imgcodecs -lopencv_imgproc -lopencv_core)
mkdir -p bin
targets=('main.cpp robot-video' 'rtsp_viewer.cpp auv-rtsp-viewer' 'stereo_calibrate.cpp stereo-calibrate'
         'tests/stereo_test.cpp stereo-test' 'tests/center_range_test.cpp stereo-center-test'
         'tests/async_range_test.cpp stereo-async-range-test')
if (( $# )); then targets=("$@"); fi
for pair in "${targets[@]}"; do
    read -r src binary <<< "$pair"
    echo "BUILD $binary"
    g++ "${common[@]}" "${flags[@]}" -c "src/video/$src" -o "bin/$binary.o"
    extra=()
    if [[ "$src" == "stereo_calibrate.cpp" ]]; then extra=(-lopencv_highgui); fi
    g++ -pthread "${sysroot[@]}" "bin/$binary.o" -o "bin/$binary" "${libs[@]}" "${link[@]}" "${extra[@]}"
done

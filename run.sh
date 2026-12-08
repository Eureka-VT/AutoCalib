#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh
exec "$STEREO_ROOT/bin/robot-video" "$STEREO_ROOT/config/video.json" "$@"

#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source scripts/env.sh
# Read active stream URLs instead of maintaining a second hard-coded address.
mapfile -t urls < <(/usr/bin/python3 - <<'PY'
import json
c=json.load(open('config/video.json'))
streams={s['name']: s['url'] for s in c['video']['streams']}
print(streams['stereo_raw'])
print(streams['stereo_undistorted'])
print(streams.get('stereo_rectified', ''))
PY
)
(( ${#urls[@]} == 3 )) || { echo 'Cannot read stream URLs' >&2; exit 1; }
case "${1:-both}" in
  raw) exec bin/auv-rtsp-viewer "${urls[0]}" "${@:2}" ;;
  undistorted) exec bin/auv-rtsp-viewer "${urls[1]}" "${@:2}" ;;
  rectified)
    [[ -n "${urls[2]}" ]] || { echo 'No rectified stream configured' >&2; exit 1; }
    exec bin/auv-rtsp-viewer "${urls[2]}" --preview-size 1600x450 "${@:2}" ;;
  both)
    bin/auv-rtsp-viewer "${urls[0]}" &
    first=$!
    trap 'kill "$first" 2>/dev/null || true' EXIT
    bin/auv-rtsp-viewer "${urls[1]}" ;;
  *) echo 'Usage: ./view.sh [both|raw|undistorted|rectified] [viewer arguments]' >&2; exit 2 ;;
esac

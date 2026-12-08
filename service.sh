#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
unit=stereo-test-video.service
case "${1:-status}" in
  start)
    if systemctl --user cat "$unit" >/dev/null 2>&1; then
      systemctl --user start "$unit"
    else
      systemd-run --user --unit="${unit%.service}" \
        --description='Local USB stereo raw, undistorted and rectified RTSP' \
        --property=Restart=on-failure --property=RestartSec=3s \
        --property="StandardOutput=append:$PWD/logs/video.log" \
        --property="StandardError=append:$PWD/logs/video.log" "$PWD/run.sh"
    fi ;;
  stop|restart|status) systemctl --user "${1:-status}" "$unit" ;;
  logs) tail -n 30 -f logs/video.log ;;
  *) echo 'Usage: ./service.sh start|stop|restart|status|logs' >&2; exit 2 ;;
esac

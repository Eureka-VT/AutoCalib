#!/usr/bin/env python3
"""Capture one decoded RTSP frame without opening the USB camera a second time."""
import json
import sys
from pathlib import Path
import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst
Gst.init(None)
path = sys.argv[1] if len(sys.argv) > 1 else 'undistorted'
if path not in ('raw', 'undistorted', 'rectified'):
    raise SystemExit('Expected raw, undistorted or rectified')
config = json.loads((Path(__file__).resolve().parent.parent / 'config/video.json').read_text())
name = f'stereo_{path}'
url = next(stream['url'] for stream in config['video']['streams'] if stream['name'] == name)
pipeline = Gst.parse_launch(
    f'rtspsrc location={url} protocols=tcp latency=50 ! '
    'rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! jpegenc ! '
    'appsink name=output sync=false max-buffers=1 drop=true')
try:
    pipeline.set_state(Gst.State.PLAYING)
    sample = pipeline.get_by_name('output').emit('try-pull-sample', 15 * Gst.SECOND)
    if sample is None:
        raise RuntimeError('No decoded RTSP frame within 15 seconds')
    buf = sample.get_buffer()
    dest = Path(__file__).resolve().parent.parent / 'logs' / f'{path}.jpg'
    dest.write_bytes(buf.extract_dup(0, buf.get_size()))
    print(dest)
finally:
    pipeline.set_state(Gst.State.NULL)

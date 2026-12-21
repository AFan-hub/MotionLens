#!/usr/bin/env python3
"""Raspberry Pi 5 + OV5647 MJPEG stream server (HTTP) with live FPS display.

Usage on the Pi:
    python3 mjpeg_server.py [width height fps port]
    python3 mjpeg_server.py              # 1280x720 @ 30fps on :8000
    python3 mjpeg_server.py 640 480 60   # 640x480 @ 60fps (OV5647 max fps mode)
    python3 mjpeg_server.py 1296 972 40  # native 2x2-binned mode, full FOV

View on the PC:
    Browser:      http://192.168.137.115:8000          (page with FPS overlay)
    Raw stream:   http://192.168.137.115:8000/stream   (for VLC etc.)
    FPS JSON:     http://192.168.137.115:8000/fps

FPS is also printed to the SSH console every 2 seconds while streaming.

Deps (Ubuntu 24.04 on Pi):
    /usr/bin/python3  +  picamera2 (pip)  +  python3-flask (apt)
"""
import argparse
import io
import threading
import time
from collections import deque

from flask import Flask, Response, jsonify


class FpsMeter:
    """Rolling FPS over the last `window` seconds of frames."""

    def __init__(self, window=2.0):
        self.window = window
        self._t = deque()
        self._lock = threading.Lock()
        self.total = 0

    def tick(self):
        now = time.monotonic()
        with self._lock:
            self._t.append(now)
            self.total += 1
            while self._t and now - self._t[0] > self.window:
                self._t.popleft()

    def value(self):
        now = time.monotonic()
        with self._lock:
            if len(self._t) < 2 or now - self._t[-1] > self.window:
                return 0.0
            dt = self._t[-1] - self._t[0]
            return (len(self._t) - 1) / dt if dt > 0 else 0.0


class StreamingOutput(io.BufferedIOBase):
    def __init__(self, fps_meter):
        self.frame = None
        self.condition = threading.Condition()
        self.fps_meter = fps_meter

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.fps_meter.tick()
            self.condition.notify_all()


app = Flask(__name__)
FPS = FpsMeter()
output = StreamingOutput(FPS)
ARGS = {}

INDEX_HTML = """<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>Pi 5 Camera</title>
<style>
  html, body { margin: 0; height: 100%; background: #000; }
  #wrap { position: relative; display: inline-block; }
  #video { display: block; max-width: 100vw; max-height: 100vh; }
  #fps {
    position: absolute; top: 10px; left: 10px;
    color: #0f0; font: bold 24px/1.2 monospace;
    background: rgba(0, 0, 0, .55); padding: 4px 10px; border-radius: 6px;
  }
</style>
</head>
<body>
<div id="wrap">
  <img id="video" src="/stream" alt="stream">
  <div id="fps">-- fps</div>
</div>
<script>
async function poll() {
  try {
    const r = await fetch('/fps', { cache: 'no-store' });
    const j = await r.json();
    document.getElementById('fps').textContent = j.fps.toFixed(1) + ' fps';
  } catch (e) {
    document.getElementById('fps').textContent = '-- fps';
  }
}
setInterval(poll, 500);
poll();
</script>
</body>
</html>
"""


def gen():
    while True:
        with output.condition:
            output.condition.wait()
            frame = output.frame
        if not frame:
            continue
        yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
               % len(frame)) + frame + b"\r\n"


@app.route("/")
def index():
    return Response(INDEX_HTML, mimetype="text/html")


@app.route("/stream")
def stream():
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/fps")
def fps():
    return jsonify(
        fps=round(FPS.value(), 1),
        width=ARGS.get("width"),
        height=ARGS.get("height"),
        requested_fps=ARGS.get("fps"),
    )


def fps_logger():
    while True:
        time.sleep(2.0)
        v = FPS.value()
        if v > 0:
            print("[mjpeg_server] %.1f fps" % v, flush=True)


def main():
    from picamera2 import Picamera2
    from picamera2.encoders import MJPEGEncoder
    from picamera2.outputs import FileOutput
    p = argparse.ArgumentParser(description="Pi 5 OV5647 MJPEG stream server")
    p.add_argument("width", nargs="?", type=int, default=1280)
    p.add_argument("height", nargs="?", type=int, default=720)
    p.add_argument("fps", nargs="?", type=float, default=30.0)
    p.add_argument("port", nargs="?", type=int, default=8000)
    a = p.parse_args()
    ARGS.update(width=a.width, height=a.height, fps=a.fps, port=a.port)

    picam2 = Picamera2()
    cfg = picam2.create_video_configuration(
        main={"size": (a.width, a.height)},
        controls={"FrameRate": a.fps},
    )
    picam2.configure(cfg)
    picam2.start_recording(MJPEGEncoder(), FileOutput(output))
    threading.Thread(target=fps_logger, daemon=True).start()
    print("[mjpeg_server] streaming %dx%d @ %.0f fps -> http://<pi-ip>:%d"
          % (a.width, a.height, a.fps, a.port), flush=True)
    app.run(host="0.0.0.0", port=a.port, threaded=True, debug=False)


if __name__ == "__main__":
    main()

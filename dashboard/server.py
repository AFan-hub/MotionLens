#!/usr/bin/python3
"""MotionLens. Only the pipe-connected IIO worker runs with privileges."""
import json
import logging
import os
import pwd
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

root = Path(__file__).resolve().parents[1]
user = pwd.getpwnam(sys.argv[1])
host = sys.argv[2]
offset = int(os.environ.get("MOTIONLENS_OFFSET_US", "0"))
if not user.pw_uid or abs(offset) > 100000:
    sys.exit("Select a normal user and a timing offset within +/-100000 us")
sensor, rate = None, None
for dev in Path("/sys/bus/iio/devices").glob("iio:device*"):
    if (dev / "name").read_text().strip().startswith("motionlens_mpu"):
        sensor = (dev / "name").read_text().strip().removeprefix("motionlens_")
        rate = int((dev / "sampling_frequency").read_text())
        if (dev / "current_timestamp_clock").read_text().strip() != "boottime":
            sys.exit("MotionLens requires IIO current_timestamp_clock=boottime")

worker = subprocess.Popen([root / "apps/telemetry"], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, bufsize=4096)
os.initgroups(user.pw_name, user.pw_gid)
os.setgid(user.pw_gid)
os.setuid(user.pw_uid)
os.environ.update(HOME=user.pw_dir, USER=user.pw_name, LOGNAME=user.pw_name)

sys.path[:0] = [str(root / "tools/camera"), str(root / "dashboard")]
import mjpeg_server as cam
from timeline import Timeline
from calibration import register, load_profile
from picamera2.encoders import JpegEncoder
from flask import Flask, Response, abort, request, send_from_directory

app = Flask(__name__, static_folder=None)
logging.getLogger("werkzeug").setLevel(logging.WARNING)
saved = load_profile(sensor, rate)
if saved and "MOTIONLENS_OFFSET_US" not in os.environ:
    offset = int(saved["offset_us"])
timeline = Timeline(offset)
last_reset = 0.0
command_lock = threading.Lock()


class Latest:
    """One slot per stream. Slow clients skip whole packets, never half a pair."""
    def __init__(self):
        self.condition = threading.Condition()
        self.value = None
        self.counter = 0

    def publish(self, value):
        with self.condition:
            self.counter += 1
            self.value = value
            self.published = time.monotonic()
            self.condition.notify_all()

    def listen(self):
        seen = 0
        while True:
            with self.condition:
                ready = self.condition.wait_for(lambda: seen != self.counter, timeout=1)
                seen = self.counter
                data = self.value if ready else None
            yield data


raw, paired, imu = Latest(), Latest(), Latest()
register(app, paired, timeline, saved)


def read_imu():
    count = 0
    for line in worker.stdout:
        s = json.loads(line)
        timeline.push(s)
        if count % (s["hz"] // 25) == 0:
            imu.publish(line.rstrip())
        count += 1


def synchronize():
    for item in raw.listen():
        if item is None:
            continue
        seq, metadata, jpeg = item
        info = timeline.match(seq, metadata)
        payload = json.dumps(info, separators=(",", ":"), allow_nan=False).encode()
        # One network-order header followed by UTF-8 metadata and the same JPEG.
        packet = struct.pack("!II", len(payload), len(jpeg)) + payload + jpeg
        paired.publish((payload, packet))


@app.before_request
def local_only():
    if request.host != host + ":8000":
        abort(403)


@app.get("/imu")
def events():
    def generate():
        for line in imu.listen():
            yield b"data: " + (line or b'{"offline":true}') + b"\n\n"
    return Response(generate(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-store"})


@app.get("/frames")
def frames():
    def generate():
        for item in paired.listen():
            if item is None:
                return
            yield item[1]
    return Response(generate(), mimetype="application/octet-stream",
                    headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.get("/sync")
def sync():
    item = paired.value
    if not item or time.monotonic() - paired.published > 1:
        return {"state": "offline"}, 503
    return Response(item[0], mimetype="application/json", headers={"Cache-Control": "no-store"})


@app.post("/calibrate")
def calibrate():
    global last_reset
    if request.headers.get("Origin") != request.host_url.rstrip("/"):
        abort(403)
    with command_lock:
        if time.monotonic() - last_reset < 3:
            abort(429)
        try:
            worker.stdin.write(b"c")
            worker.stdin.flush()
        except BrokenPipeError:
            abort(503)
        last_reset = time.monotonic()
    return "", 202


@app.get("/")
@app.get("/<name>")
def page(name="index.html"):
    if name not in ("index.html", "calibration.html", "style.css", "app.js", "board.js"):
        abort(404)
    return send_from_directory(root / "dashboard", name, max_age=0)


app.add_url_rule("/stream", view_func=cam.stream)
app.add_url_rule("/fps", view_func=cam.fps)
cam.ARGS.update(width=1280, height=720, fps=30)
encoder = JpegEncoder(q=85)


def on_frame(req):
    # Own the pixels and metadata together before Picamera2 recycles the request.
    jpeg = encoder.encode_func(req, "main")
    raw.publish((req.request.sequence, req.get_metadata(), jpeg))
    cam.output.write(jpeg)


camera = cam.Picamera2()
camera.configure(camera.create_video_configuration(
    main={"size": (cam.ARGS["width"], cam.ARGS["height"]), "format": "YUV420"},
    controls={"FrameRate": cam.ARGS["fps"]}))
camera.post_callback = on_frame
for fn in (read_imu, synchronize):
    threading.Thread(target=fn, daemon=True).start()
camera.start()
try:
    with raw.condition:
        if not raw.condition.wait_for(lambda: raw.value is not None, timeout=4):
            sys.exit("No camera frames")
    worker.stdin.write(b"s")
    worker.stdin.flush()
    app.run(host=host, port=8000, threaded=True, debug=False, use_reloader=False)
finally:
    camera.stop()
    camera.close()
    worker.stdin.close()

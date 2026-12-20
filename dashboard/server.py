#!/usr/bin/python3
"""Start with dashboard/start.sh. Only the pipe-connected IIO reader needs root."""
import os
import pwd
import subprocess
import sys
import threading
import time
from pathlib import Path

root = Path(__file__).resolve().parents[1]
user = pwd.getpwnam(sys.argv[1])
host = sys.argv[2]
if not user.pw_uid:
    sys.exit("Select an unprivileged web user")

worker = subprocess.Popen([root / "apps/telemetry"], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, bufsize=4096)
os.initgroups(user.pw_name, user.pw_gid)
os.setgid(user.pw_gid)
os.setuid(user.pw_uid)
os.environ.update(HOME=user.pw_dir, USER=user.pw_name, LOGNAME=user.pw_name)

sys.path.insert(0, str(root / "tools/camera"))
import mjpeg_server as cam
from flask import Flask, Response, abort, request, send_from_directory

app = Flask(__name__, static_folder=None)
changed = threading.Condition()
latest = None
counter = 0
last_reset = 0.0


def read_imu():
    global latest, counter
    for line in worker.stdout:
        with changed:
            latest = line
            counter += 1
            changed.notify_all()
    with changed:
        latest = None
        changed.notify_all()


def events():
    seen = 0
    while True:
        with changed:
            if not changed.wait_for(lambda: seen != counter, timeout=1):
                yield_data = b'{"offline":true}'
            else:
                seen = counter
                yield_data = latest or b'{"offline":true}'
        yield b"data: " + yield_data.rstrip() + b"\n\n"


@app.before_request
def local_only():
    if request.host != host + ":8000":
        abort(403)


@app.get("/imu")
def imu():
    return Response(events(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-store"})


@app.post("/calibrate")
def calibrate():
    global last_reset
    if request.headers.get("Origin") != request.host_url.rstrip("/"):
        abort(403)
    with changed:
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
    if name not in ("index.html", "style.css", "app.js", "board.js"):
        abort(404)
    return send_from_directory(root / "dashboard", name, max_age=0)


app.add_url_rule("/stream", view_func=cam.stream)
app.add_url_rule("/fps", view_func=cam.fps)
cam.ARGS.update(width=1280, height=720, fps=30)
threading.Thread(target=read_imu, daemon=True).start()
camera = cam.Picamera2()
camera.configure(camera.create_video_configuration(
    main={"size": (cam.ARGS["width"], cam.ARGS["height"])},
    controls={"FrameRate": cam.ARGS["fps"]}))
camera.start_recording(cam.MJPEGEncoder(), cam.FileOutput(cam.output))
with cam.output.condition:
    cam.output.condition.wait_for(lambda: cam.output.frame is not None, timeout=3)
worker.stdin.write(b"s")
worker.stdin.flush()
try:
    app.run(host=host, port=8000, threaded=True, debug=False, use_reloader=False)
finally:
    camera.stop_recording()
    camera.close()
    worker.stdin.close()

#!/usr/bin/python3
"""Standalone USB MJPEG preview. No recording, audio or IMU processing."""
import argparse
import logging
import os
import threading
import time
from collections import deque
from pathlib import Path

import av
from flask import Flask, Response

app = Flask(__name__, static_folder=None)
changed = threading.Condition()
times = deque(maxlen=60)
frame = None
seq = 0


def capture():
    global frame, seq
    av.logging.set_level(av.logging.ERROR)
    while True:
        try:
            opts = dict(input_format="mjpeg", video_size=args.size, framerate="30")
            with av.open(args.device, format="v4l2", options=opts) as source:
                for packet in source.demux(video=0):
                    data = bytes(packet)
                    if not data.startswith(b"\xff\xd8") or b"\xff\xd9" not in data[-64:]:
                        continue
                    with changed:
                        times.append(time.monotonic())
                        frame = data
                        seq += 1
                        changed.notify_all()
        except (av.FFmpegError, OSError) as exc:
            logging.warning("USB camera: %s", exc)
        with changed:
            times.clear()
            frame = None
        time.sleep(2)


@app.get("/stream")
def stream():
    def generate():
        seen = -1
        while True:
            with changed:
                if not changed.wait_for(lambda: frame and seen != seq, timeout=4):
                    return
                seen, jpeg = seq, frame
            yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                   % len(jpeg)) + jpeg + b"\r\n"
    return Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame",
                    headers={"Cache-Control": "no-store"})


@app.get("/fps")
def fps():
    with changed:
        ready = len(times) > 1 and time.monotonic()-times[-1] < 1
        rate = (len(times)-1)/(times[-1]-times[0]) if ready else 0
        return dict(fps=round(rate, 1), frames=seq, size=args.size, format="MJPEG")


@app.get("/")
def home():
    return """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MotionLens · USB 实时预览</title>
<style>
body{margin:0;background:#0d1423;color:#ecf2ff;font:15px system-ui,sans-serif}
main{width:min(94%,154vh,1560px);margin:3vh auto}
header,footer{display:flex;align-items:center;gap:14px;padding:14px 0;flex-wrap:wrap}
strong{font:700 23px Arial;letter-spacing:-1px}span{color:#acbbd6}
b{margin-left:auto;color:#5de3bf;font-size:14px}
img{width:100%;aspect-ratio:16/9;display:block;object-fit:contain;background:#050810;border-radius:14px}
button{margin-left:auto;color:white;background:#355cf1;border:0;padding:9px 20px;border-radius:9px;cursor:pointer}
</style><main><header><strong>MotionLens</strong><span>USB 相机预览</span><b>连接中</b></header>
<img id="video" alt="等待 USB 摄像头" src="/stream">
<footer><span id="info">UVC · MJPEG</span><button>全屏预览</button></footer></main>
<script>
const video=document.querySelector('img'),state=document.querySelector('b');
document.querySelector('button').onclick=()=>video.requestFullscreen();
let retry;
function reconnect(){clearTimeout(retry);retry=setTimeout(()=>{retry=null;video.src='/stream?'+Date.now()},1800)}
video.onerror=reconnect;
async function status(){
 try{
  const s=await (await fetch('/fps',{cache:'no-store',signal:AbortSignal.timeout(2500)})).json();
  state.textContent=s.fps&&video.naturalWidth?'● 直播中 · '+s.fps.toFixed(1)+' FPS':'等待图像';
  document.querySelector('#info').textContent='UVC · MJPEG · '+s.size.replace('x',' × ');
 }catch{state.textContent='连接中断';if(!retry)reconnect()}
 setTimeout(status,1000)
}
status();
</script></html>"""


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    candidates = sorted(Path("/dev/v4l/by-id").glob("usb-*-video-index0"))
    p.add_argument("--device", default=str(candidates[0]) if len(candidates)==1 else None)
    p.add_argument("--host", default=(os.getenv("SSH_CONNECTION","").split()[2:3] or ["127.0.0.1"])[0])
    p.add_argument("--size", default="1920x1080", choices=["1920x1080","1280x720"])
    args = p.parse_args()
    if not args.device:
        p.error("Specify the USB video capture node with --device")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    threading.Thread(target=capture, daemon=True).start()
    app.run(host=args.host, port=8001, threaded=True, use_reloader=False)

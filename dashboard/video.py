"""Acquire a JPEG and its own camera time, before any IMU offset is applied."""
import logging
import os
from pathlib import Path
import subprocess
import threading


class Camera:
    def __init__(self, root):
        self.helper = root / "tools/camera/uvc_capture"
        self.csi = os.environ.get("MOTIONLENS_CAMERA", "usb") == "ov5647"
        if self.csi:
            self.key, self.label, self.size = "ov5647", "OV5647", (1280, 720)
            self.profile = root / "dashboard/calibration.local.json"
            return
        self.device = Path(os.environ["MOTIONLENS_DEVICE"])
        self.label = "USB · UVC"
        self.key = self.device.name
        self.size = {"1080p": (1920, 1080), "720p": (1280, 720)}[os.environ["MOTIONLENS_SIZE"]]
        self.profile = root / f"dashboard/calibration.usb-{self.size[1]}p.json"
        self.stop_event = threading.Event()
        self.reader = None

    def start(self, publish):
        if not self.csi:
            threading.Thread(target=self.usb, args=(publish,), daemon=True).start()
            return
        from picamera2 import Picamera2
        from picamera2.encoders import JpegEncoder
        encoder = JpegEncoder(q=85)
        self.camera = Picamera2()

        def on_frame(req):
            md = req.get_metadata()
            ts, exp = md.get("SensorTimestamp", 0), md.get("ExposureTime", 0)
            meta = dict(sensor_ns=ts, exposure_us=exp, source="CSI",
                        reference_ns=ts-exp*500 if ts and exp else None)
            publish(req.request.sequence, meta, encoder.encode_func(req, "main"))

        self.camera.configure(self.camera.create_video_configuration(
            main={"size": self.size, "format": "YUV420"}, controls={"FrameRate": 30}))
        self.camera.post_callback = on_frame
        self.camera.start()

    def usb(self, publish):
        # Retain the stable by-id path across USB disconnects and re-enumeration.
        cmd = [self.helper, self.device, *map(str, self.size)]
        while not self.stop_event.is_set():
            with subprocess.Popen(cmd, stdout=subprocess.PIPE) as self.reader:
                pipe = self.reader.stdout
                for header in pipe:
                    seq, mono, boot, src, size = header.split()
                    jpeg = pipe.read(int(size))
                    if len(jpeg) != int(size):
                        break
                    end = jpeg.rfind(b"\xff\xd9", -64)
                    if end < 0:
                        continue
                    # Auto exposure control values are not per-frame metadata.
                    meta = dict(sensor_ns=int(boot), mono_ns=int(mono), source=src.decode(),
                                reference_ns=int(boot), exposure_us=None)
                    publish(int(seq), meta, jpeg[:end+2])
            if not self.stop_event.wait(2):
                logging.warning("Camera interrupted; reopening %s", self.device)

    def close(self):
        if self.csi:
            self.camera.stop()
            self.camera.close()
        else:
            self.stop_event.set()
            if self.reader:
                self.reader.terminate()

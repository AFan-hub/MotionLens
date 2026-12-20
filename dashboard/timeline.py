"""Frame-time sampling of the full-rate IIO orientation history (BOOTTIME ns)."""
from collections import deque
from math import acos, hypot, sin
from threading import Condition
from time import CLOCK_BOOTTIME, clock_gettime_ns, monotonic


def slerp(a, b, u):
    # q and -q encode the same rotation. Choose the short arc on the unit sphere.
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0:
        b = [-v for v in b]
        dot = -dot
    if dot > 0.9995:
        left, right = 1 - u, u
    else:
        angle = acos(dot)
        left, right = sin((1 - u) * angle), sin(u * angle)
    q = [left * x + right * y for x, y in zip(a, b)]
    norm = hypot(*q)
    return [v / norm for v in q]


def interpolate(history, target):
    """Called with lock held. No extrapolation, including across calibration."""
    if not history or target < history[0]["ns"]:
        return {"state": "history"}
    if target > history[-1]["ns"]:
        return {"state": "late"}
    right = history[-1]
    for left in reversed(history):
        if left["ns"] <= target:
            break
        right = left

    span = right["ns"] - left["ns"]
    if (left["segment"] != right["segment"] or
            left["epoch"] != right["epoch"] or
            span > 1_500_000_000 // left["hz"]):
        return {"state": "gap"}
    u = (target - left["ns"]) / span if span else 0.0
    result = dict(state="matched", left_ns=left["ns"], right_ns=right["ns"],
                  alpha=u, q=slerp(left["q"], right["q"], u))
    for key in ("a", "g"):
        result[key] = [x + u * (y - x) for x, y in zip(left[key], right[key])]
    return result


class Timeline:
    def __init__(self, offset_us=0):
        self.offset_us = offset_us
        self.changed = Condition()
        self.samples = deque(maxlen=1024)
        self.last = None
        self.arrival = 0

    def push(self, s):
        with self.changed:
            if (not self.last or not s.get("q") or self.last["epoch"] != s["epoch"]
                    or self.last["ns"] >= s["ns"]):
                self.samples.clear()
            self.last = s
            self.arrival = monotonic()
            if "q" in s:
                self.samples.append(s)
            self.changed.notify_all()

    def match(self, sequence, metadata):
        ts = metadata.get("SensorTimestamp", 0)
        exposure = metadata.get("ExposureTime", 0)
        frame = dict(frame=sequence, sensor_ns=ts, exposure_us=exposure,
                     offset_us=self.offset_us)
        if not ts or not exposure:
            return dict(frame, state="metadata")
        # Raspberry Pi SOF marks first pixel readout. Use first-row mid-exposure.
        target = ts - exposure * 500 + frame["offset_us"] * 1000
        frame.update(target_ns=target, t=target / 1e6)
        if not 0 <= clock_gettime_ns(CLOCK_BOOTTIME) - ts < 1_000_000_000:
            return dict(frame, state="clock")
        with self.changed:
            # The IIO reader can deliver a batch after the JPEG. Wait at most
            # 55 ms for a right endpoint without holding up camera acquisition.
            self.changed.wait_for(lambda: not self.samples or
                                  self.samples[-1]["ns"] >= target, timeout=0.055)
            if not self.last or monotonic() - self.arrival > 0.25:
                return dict(frame, state="offline")
            s = self.last
            frame.update(hz=s["hz"], sensor=s["sensor"], epoch=s["epoch"])
            if "progress" in s:
                return dict(frame, state="calibrating", progress=s["progress"])
            if abs(s["ns"] - target) > 500_000_000:
                return dict(frame, state="clock")
            frame.update(interpolate(self.samples, target))
            return frame

"""ChArUco calibration at the active video size. Board units are squares."""
import json
import threading
import time

import cv2 as cv
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R, Slerp

BOARD = cv.aruco.CharucoBoard((10, 7), 1., .73, cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50))
POINTS = BOARD.getChessboardCorners()
VIEWS = 14
SECONDS = 22


def intrinsics(views, size):
    scale = size[0] / 1280
    objects, pixels = zip(*views)
    # Constrain the poorly observed 3rd radial term. Keep two tangential terms.
    rms, k, dist, rv, tv = cv.calibrateCamera(list(objects), list(pixels), size,
                                             None, None, flags=cv.CALIB_FIX_K3)
    errors = []
    for xyz, uv, r, t in zip(objects, pixels, rv, tv):
        pred = cv.projectPoints(xyz, r, t, k, dist)[0].reshape(-1, 2)
        errors.append(np.sqrt(np.mean(np.sum((pred - uv) ** 2, axis=1))))
    worst = int(np.argmax(errors))
    if len(views) > 11 and errors[worst] > max(scale, 2 * np.median(errors)):
        return intrinsics(views[:worst] + views[worst + 1:], size)
    normals = R.from_rotvec(np.array(rv).reshape(-1, 3)).as_matrix()[:, :2, 2]
    if np.linalg.svd(normals - normals.mean(0), compute_uv=False)[1] < .23:
        raise ValueError("倾角变化不足，请分别左右斜拍和上下斜拍")
    hull = cv.convexHull(np.vstack(pixels))
    if cv.contourArea(hull) < .35 * np.prod(size):
        raise ValueError("覆盖不足，请让角点分布到取景框四周")
    if not (0 <= rms < 1.2*scale and 300 < k[0,0]/scale < 2400 and .85 < k[0,0]/k[1,1] < 1.15
            and abs(k[0,2]/scale-640) < 180 and abs(k[1,2]/scale-360) < 130 and np.isfinite(dist).all()):
        raise ValueError("重投影误差或内参异常，请避免屏幕反光、模糊和拉伸")
    return dict(size=list(size), K=k.tolist(), distortion=dist.ravel().tolist(),
                rms_px=float(rms), views=len(views))


def board_pose(xyz, uv, profile):
    k, d = np.array(profile["K"]), np.array(profile["distortion"])
    ok, r, t = cv.solvePnP(xyz, uv, k, d)
    if not ok or t[2, 0] <= 0:
        return None
    pred = cv.projectPoints(xyz, r, t, k, d)[0].reshape(-1, 2)
    if np.sqrt(np.mean(np.sum((pred - uv)**2, axis=1))) > 2.0 * profile["size"][0] / 1280:
        return None
    return r.ravel()


def fit_alignment(poses, samples):
    """Fit R_cam_from_imu and an effective time offset from relative rotations."""
    if len(poses) < 80 or len(samples) < 100:
        raise ValueError("有效帧不足，请保持标定图可见，增加照明并降低转速")
    t = np.array([s["ns"] for s in samples]) * 1e-9
    dt = np.diff(t)
    if np.any(dt <= 0) or samples[0]["epoch"] != samples[-1]["epoch"]:
        raise ValueError("IMU 已重新标定，请重试")
    w = np.deg2rad([s["g"] for s in samples])
    bad = (dt > 1.5 / samples[0]["hz"]) | (np.diff([s["segment"] for s in samples]) != 0)
    # Relative rotations cancel the initial orientation. Exclude every window
    # crossing a gap, including all candidate time shifts in the search.
    inc = R.from_rotvec(.5 * (w[1:] + w[:-1]) * dt[:, None]).as_matrix()
    mats = [np.eye(3)]
    for step in inc:
        mats.append(mats[-1] @ step)
    imu = Slerp(t, R.from_matrix(mats))
    ts = np.array([p[0] for p in poses]) * 1e-9
    cam = R.from_rotvec(np.array([p[1] for p in poses]))
    i = np.arange(len(ts))
    j = np.minimum(np.searchsorted(ts, ts + .18), len(ts)-1)
    good = ((ts[j]-ts > .15) & (ts[j]-ts < .28) &
            (ts > t[0]+.105) & (ts[j] < t[-1]-.105))
    for g in np.flatnonzero(bad):
        good &= (ts[j]+.105 < t[g]) | (ts-.105 > t[g+1])
    i, j = i[good], j[good]
    # Board -> camera rotations, with a stationary board.
    visual = (cam[i] * cam[j].inv()).as_rotvec()
    if len(i) < 60 or np.linalg.svd(visual, compute_uv=False)[1] < .32:
        raise ValueError("运动不足，请绕至少两个不同轴来回转动，避免只平移")
    def vectors(ms):
        return (imu(ts[i]+ms*.001).inv() * imu(ts[j]+ms*.001)).as_rotvec()

    def fit(mask):
        v = visual[mask]
        if len(v)<20 or np.linalg.svd(v, compute_uv=False)[1] < .12:
            raise ValueError("请在前后两段都重复左右、上下、侧倾动作")
        def initial(ms):
            u = vectors(ms)[mask]
            rot = R.align_vectors(v, u)[0]
            return np.median(np.linalg.norm(rot.apply(u)-v, axis=1)), np.r_[rot.as_rotvec(), ms]
        _, seed = min((initial(ms) for ms in range(-75, 76, 5)), key=lambda x:x[0])
        def residual(x):
            return (R.from_rotvec(x[:3]).apply(vectors(x[3])[mask])-v).ravel()
        opt = least_squares(residual, seed, loss="soft_l1", f_scale=.006,
                            bounds=([-np.inf]*3+[-80], [np.inf]*3+[80]))
        return R.from_rotvec(opt.x[:3]), opt.x[3]

    first = ts[i] < (ts[0]+ts[-1])*.5
    a, da = fit(first)
    b, db = fit(~first)
    drift = np.rad2deg((a.inv()*b).magnitude())
    if drift > 6 or abs(da-db)>18:
        raise ValueError(f"两段不一致（{drift:.1f}° / {abs(da-db):.1f} ms），检查胶带、屏幕是否移动后重试")
    rotation, shift = fit(np.ones(len(i), dtype=bool))
    def error(ms):
        return np.rad2deg(np.linalg.norm(rotation.apply(vectors(ms))-visual, axis=1))
    err = np.median(error(shift))
    if abs(shift)>77 or err > 1.6 or err > .35*np.rad2deg(np.median(np.linalg.norm(visual,axis=1))):
        raise ValueError("旋转残差过大或偏移触及边界，请稳定固定并重复动作")
    if min(np.median(error(shift+d)) for d in (-20,20)) < err+.04:
        raise ValueError("时间偏移无法区分，请交替加减速和反向转动")
    return dict(R_cam_from_imu=rotation.as_matrix().tolist(), offset_us=round(shift*1000),
                median_deg=float(err), halves_deg=float(drift), halves_ms=float(abs(da-db)),
                pairs=len(i))

class Session:
    """One active operator. Images stay in RAM and only solved parameters persist."""
    def __init__(self, paired, timeline, camera):
        self.camera = camera
        self.paired, self.timeline = paired, timeline
        self.guard = threading.Lock()
        self.profile = None
        self.state = dict(stage="idle", message="保持模组静止至 IMU 就绪，再开始标定")
        self.thread = None
        self.stop = threading.Event()
        self.detector = cv.aruco.CharucoDetector(BOARD)

    def start(self, mode):
        with self.guard:
            if mode == "stop":
                self.stop.set()
                return True
            if self.thread and self.thread.is_alive():
                return False
            if mode not in ("lens","motion") or (mode=="motion" and not self.profile):
                return False
            if mode == "lens":
                self.profile = None
            self.stop.clear()
            self.state = dict(stage=mode, message="正在准备")
            self.thread = threading.Thread(target=self.run, args=(mode,), daemon=True)
            self.thread.start()
            return True

    def run(self, mode):
        try:
            self.capture(mode)
        except Exception as exc:
            if not isinstance(exc, ValueError):
                import traceback
                traceback.print_exc()
            self.state = dict(stage="error", message=str(exc)[:140], retry=mode)

    def capture(self, mode):
        scale = self.camera.size[0] / 1280
        lens = mode=="lens"
        views, signatures, poses, samples = [], [], [], []
        last = 0
        started = time.monotonic()
        for packet in self.paired.listen():
            now = time.monotonic()
            if self.stop.is_set():
                self.state = dict(stage="idle", message="已停止，本轮数据已丢弃")
                return
            if now-started > (300 if lens else SECONDS):
                break
            if not packet:
                raise ValueError("没有相机数据")
            meta = json.loads(packet[0])
            if not lens:
                with self.timeline.changed:
                    cutoff = samples[-1]["ns"] if samples else meta.get("sensor_ns", 0)-300000000
                    batch = []
                    for sample in reversed(self.timeline.samples):
                        if sample["ns"] <= cutoff:
                            break
                        batch.append(sample)
                    samples.extend(reversed(batch))
            if meta["state"] != "matched":
                self.state = dict(stage=mode, message="等待 IMU 数据，标定期间请静置模组")
                continue
            if lens and now-last < .18:
                continue
            last = now
            jpg = np.frombuffer(packet[1], dtype=np.uint8, offset=8+len(packet[0]))
            image = cv.imdecode(jpg, cv.IMREAD_GRAYSCALE)
            corners, ids, _, _ = self.detector.detectBoard(image)
            count = 0 if ids is None else len(ids)
            msg = "让摄像头对准图案，调整距离或亮度"
            if count >= 16:
                xyz, uv = POINTS[ids.ravel()], corners.reshape(-1,2)
                area = cv.contourArea(cv.convexHull(uv))
                if area < 38000 * scale**2:
                    msg = "请靠近屏幕，放大取景中的图案"
                elif lens:
                    H = cv.findHomography(xyz[:,:2],uv,0)[0]
                    if H is None:
                        continue
                    key = cv.perspectiveTransform(POINTS[[0,8,45,53],None,:2].copy(),H)
                    if np.linalg.norm(meta["g"]) > 4:
                        msg = "换好角度后停稳约一秒"
                    elif any(np.linalg.norm(key-old)<110*scale for old in signatures):
                        msg = "换个位置或倾角，再停稳"
                    else:
                        signatures.append(key)
                        views.append((xyz,uv))
                        msg = "已采纳，请移动到下一个视角"
                        last += .46
                else:
                    pose = board_pose(xyz,uv,self.profile)
                    if pose is not None:
                        # Always solve against the original, uncompensated reference.
                        poses.append((meta["reference_ns"],pose))
                        msg = "保持图案可见，交替左右、上下、侧倾"
                    else:
                        msg = "画面模糊，请减慢转动或增加照明"
            self.state = dict(stage=mode, message=msg, corners=count, views=len(views),
                              frames=len(poses), left=max(0, int(SECONDS+1-(now-started))))
            if len(views)>=VIEWS:
                break
        self.state = dict(stage="busy", message="正在求解，请稍候")
        if lens:
            if len(views)<VIEWS:
                raise ValueError("视角不足，采集超时，请重新开始")
            self.profile = intrinsics(views, self.camera.size)
            self.state = dict(stage="ready", message="内参通过，请准备连续转动", lens=self.profile)
        else:
            alignment = fit_alignment(poses,samples)
            result = dict(self.profile, **alignment, sensor=samples[-1]["sensor"],
                          hz=samples[-1]["hz"], camera=self.camera.key)
            tmp = self.camera.profile.with_suffix(".tmp")
            tmp.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
            tmp.replace(self.camera.profile)
            self.timeline.offset_us = result["offset_us"]
            self.state = dict(stage="done",message="标定通过，固定时延已生效",result=result)


def load_profile(sensor, rate, camera):
    # Never apply another model's result or a measurement for a different ODR.
    try:
        cfg = json.loads(camera.profile.read_text())
        if (cfg["camera"] == camera.key and cfg["size"] == list(camera.size)
                and cfg["sensor"] == sensor and cfg["hz"] == rate
                and abs(int(cfg["offset_us"])) <= 80000):
            return cfg
    except (OSError, KeyError, ValueError, TypeError):
        pass
    return None


def register(app, paired, timeline, saved, camera):
    from flask import Response, request, abort
    lock = threading.Lock()
    session = None

    @app.get("/cal/camera")
    def camera_info():
        return dict(camera=camera.label, size=camera.size)

    @app.get("/cal/board.png")
    def board():
        image = BOARD.generateImage((1400,980))
        return Response(cv.imencode(".png",image)[1].tobytes(),mimetype="image/png")

    @app.get("/cal/state")
    def state():
        if not session:
            if saved:
                return dict(stage="done", message="上次标定已保存，若重新粘贴过请重新采集",result=saved)
            return dict(stage="idle", message="等待开始")
        return dict(session.state, can_move=session.profile is not None)

    @app.post("/cal/<mode>")
    def command(mode):
        nonlocal session
        if request.headers.get("Origin") != request.host_url.rstrip("/"):
            abort(403)
        with lock:
            if session is None:
                session = Session(paired,timeline,camera)
            if not session.start(mode):
                abort(409)
        return "",202

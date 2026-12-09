"""Visual-inertial SLAM on a teleop recording: builds the 3D map and draws the rover's path, live in Rerun.

    python vslam.py ~/Downloads/teleop_20261209_170445.rrd           # opens the Rerun viewer and builds it live
    python vslam.py FILE.rrd --realtime                              # ...at the speed it was recorded
    python vslam.py FILE.rrd --no-viewer                             # just write the results

It writes, next to the recording:
    FILE_slam.rrd          the map growing keyframe by keyframe, the rover (red dot + box) and its path, the camera
                           image in its frustum, and how tracking went (open it again with `rerun FILE_slam.rrd`)
    FILE_map.ply           the fused coloured point cloud (MeshLab, CloudCompare, Blender, Open3D...)
    FILE_trajectory.csv    the rover's pose for every video frame

How it works (RGB-D visual odometry, loosely coupled with the IMU):
  - The colour video is decoded and every frame gets ORB features, spread over the whole picture.
  - The depth (from the OAK's stereo pair, already aligned to the colour camera) gives keyframes their features
    in 3D. Each new frame is matched to the last few keyframes' 3D points and its pose solved with PnP + RANSAC.
  - The IMU predicts each frame's rotation (the OAK's gyro when the recording has it, else the board's BNO055).
    That prediction guides the matching, is blended into the visual rotation, keeps gravity pointing down (no
    roll/pitch drift), and carries the pose through blurred or blank frames where vision has nothing.
  - A new keyframe is made when the view has moved on, from a frame whose depth was taken at the same moment.
    Its depth is turned into a coloured point cloud and added to the map.
There's no loop closure: on a long drive the map slowly drifts, so a loop back to the start may not line up.
Needs: numpy, opencv-python, av, rerun-sdk (the same as rrd_check.py).
"""
import argparse
import csv
import json
import os
import sys
import time
import warnings

import numpy as np

warnings.filterwarnings("ignore", message="All-NaN slice")  # pixels with no depth around them: expected

FEAT_W, FEAT_H = 960, 540           # features are found at this size (the video is 1080p or more)
R_BC_DEFAULT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # camera (x right, y down, z fwd) -> rover
CAM_XYZ_DEFAULT = np.array([0.15, 0.0, 0.10])

# ------------------------------------------------------------------------------------------ rotation helpers


def rodrigues(v):
    import cv2
    return cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def rotvec(R):
    import cv2
    return cv2.Rodrigues(np.asarray(R, float))[0].ravel()


def angle_deg(R) -> float:
    return float(np.degrees(np.linalg.norm(rotvec(R))))


def quat_to_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """xyzw"""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    return np.array(q)


def slerp_R(Ra, Rb, s: float):
    """s=0 gives Ra, s=1 gives Rb."""
    return Ra @ rodrigues(s * rotvec(Ra.T @ Rb))


def align(a, b, gain: float):
    """A rotation turning unit vector a part of the way (gain) toward unit vector b."""
    ax = np.cross(a, b)
    s, c = np.linalg.norm(ax), float(np.dot(a, b))
    if s < 1e-9:
        return np.eye(3)
    return rodrigues(ax / s * gain * np.arctan2(s, c))


# ------------------------------------------------------------------------------------------ the recording


def _unwrap(x):
    while isinstance(x, list) and len(x) == 1 and isinstance(x[0], list):
        x = x[0]
    return x


def load(path: str) -> dict:
    from rerun.chunk import RrdReader

    d = {"video": [], "depth": [], "bno": [], "gyro": [], "acc": [], "K": None, "res": None,
         "mount_t": None, "mount_R": None, "calib": None}
    for ch in RrdReader(path).stream():
        e = ch.entity_path
        rb = ch.to_record_batch()
        names = set(rb.schema.names)

        def col(n):
            return rb.column(n).to_pylist()

        if ch.is_static:
            if "Pinhole:image_from_camera" in names and (d["K"] is None or e == "/world/rover/camera"):
                d["K"] = np.array(_unwrap(col("Pinhole:image_from_camera")[-1]), float).reshape(3, 3).T
                if "Pinhole:resolution" in names:
                    d["res"] = tuple(int(v) for v in _unwrap(col("Pinhole:resolution")[-1]))
            if e == "/world/rover/camera":
                if "Transform3D:translation" in names:
                    d["mount_t"] = np.array(_unwrap(col("Transform3D:translation")[-1]), float)
                if "Transform3D:mat3x3" in names:
                    d["mount_R"] = np.array(_unwrap(col("Transform3D:mat3x3")[-1]), float).reshape(3, 3).T
            if e == "/calibration" and "TextDocument:text" in names:
                d["calib"] = col("TextDocument:text")[-1][0]
            continue
        if "time" not in names:
            continue
        t = rb.column("time").cast("int64").to_numpy() / 1e9
        if e == "/camera/rgb" and "VideoStream:sample" in names:
            for ti, s in zip(t, col("VideoStream:sample")):
                if s is not None:
                    d["video"].append((ti, bytes(_unwrap(s))))
        elif e in ("/world/rover/camera/depth", "/depth/image") and "EncodedDepthImage:blob" in names:
            for ti, b in zip(t, col("EncodedDepthImage:blob")):
                if b is not None:
                    d["depth"].append((ti, bytes(_unwrap(b))))
        elif e == "/world/rover" and "Transform3D:quaternion" in names:
            for ti, q in zip(t, col("Transform3D:quaternion")):
                if q is not None:
                    d["bno"].append((ti, _unwrap(q)))
        elif e in ("/oak/imu/gyro", "/oak/imu/accel") and "Scalars:scalars" in names:
            key = "gyro" if e.endswith("gyro") else "acc"
            for ti, v in zip(t, col("Scalars:scalars")):
                if v is not None and len(v) == 3:
                    d[key].append((ti, v))
    for k in ("video", "depth", "bno", "gyro", "acc"):
        d[k].sort(key=lambda x: x[0])
    return d


# ------------------------------------------------------------------------------------------ IMUs


class Imu:
    """Orientation of the IMU's own frame (in its own world) over time, plus where "down" is."""
    name = ""

    def __init__(self, t, Rs, R_ci):
        self.t = np.asarray(t)
        self.Rs = Rs
        self.R_ci = R_ci   # IMU frame -> camera frame (rotation vectors: w_cam = R_ci @ w_imu)

    def R_at(self, t):
        i = int(np.searchsorted(self.t, t))
        if i <= 0:
            return self.Rs[0]
        if i >= len(self.t):
            return self.Rs[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        s = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return slerp_R(self.Rs[i - 1], self.Rs[i], s)

    def delta_cam(self, t0, t1):
        """The camera's rotation from t0 to t1 (camera at t1, in the camera frame at t0)."""
        dR = self.R_at(t0).T @ self.R_at(t1)
        return self.R_ci @ dR @ self.R_ci.T

    def down_cam(self, t):
        return None


class BnoImu(Imu):
    name = "BNO055 on the board (orientation, ~20 Hz)"

    def __init__(self, samples, R_bc, lag):
        t = [s[0] - lag for s in samples]  # stamped when the Jetson got it: a little after it was true
        Rs = [quat_to_R(*q) for _, q in samples]
        super().__init__(t, Rs, R_bc.T)  # the BNO055's axes are the rover's (x forward, y left, z up)

    def down_cam(self, t):
        return self.R_ci @ (self.R_at(t).T @ np.array([0.0, 0.0, -1.0]))


class OakImu(Imu):
    name = "OAK's own IMU (gyro + accelerometer, 200 Hz)"

    def __init__(self, gyro, acc, R_ci):
        t = np.array([g[0] for g in gyro])
        w = np.array([g[1] for g in gyro], float)
        Rs, R = [np.eye(3)], np.eye(3)
        for i in range(1, len(t)):
            R = R @ rodrigues(0.5 * (w[i] + w[i - 1]) * (t[i] - t[i - 1]))
            Rs.append(R)
        super().__init__(t, Rs, R_ci)
        self.at = np.array([a[0] for a in acc])
        self.a = np.array([a[1] for a in acc], float)

    def down_cam(self, t):
        if not len(self.at):
            return None
        m = np.abs(self.at - t) < 0.25
        if m.sum() < 5:
            return None
        a = self.a[m].mean(axis=0)
        n = np.linalg.norm(a)
        if not 8.0 < n < 11.6:  # accelerating, not just gravity: no use
            return None
        return self.R_ci @ (-a / n)


def oak_imu_to_cam(calib_json):
    """The IMU-to-colour-camera rotation from the OAK's calibration (None if it isn't there)."""
    try:
        ext = json.loads(calib_json)["imuExtrinsics"]
        R = np.array(ext["rotationMatrix"], float)
        if ext.get("toCameraSocket", -1) == 0 and abs(np.linalg.det(R) - 1) < 0.01:
            return R
    except Exception:
        pass
    return None


# ------------------------------------------------------------------------------------------ images


class Frames:
    """Decodes the H.264 stream, finds ORB features on each frame."""

    def __init__(self, video):
        import av
        import cv2
        self.cv2 = cv2
        self.video = video
        self.cc = av.CodecContext.create("h264", "r")
        self.orb = cv2.ORB_create(nfeatures=5000, fastThreshold=10)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    def __iter__(self):
        times = []
        for t, data in self.video:
            times.append(t)
            try:
                import av
                frames = self.cc.decode(av.Packet(data))
            except Exception:
                times.pop()
                continue
            for fr in frames:
                yield self._one(times.pop(0), fr)
        for fr in self.cc.decode(None):
            if times:
                yield self._one(times.pop(0), fr)

    def _one(self, t, fr):
        cv2 = self.cv2
        bgr = fr.reformat(width=FEAT_W, height=FEAT_H, format="bgr24").to_ndarray()
        gray = self.clahe.apply(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        kps = self.orb.detect(gray, None)
        kps = bucket(kps, FEAT_W, FEAT_H)
        kps, des = self.orb.compute(gray, kps)
        pts = np.array([k.pt for k in kps], np.float32).reshape(-1, 2)
        small = cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA)
        sharp = float(cv2.Laplacian(gray, cv2.CV_32F).var())
        return t, pts, des if des is not None else np.zeros((0, 32), np.uint8), small, sharp


def bucket(kps, w, h, cols=12, rows=8, per=30):
    """Keep the strongest few features in each cell, so the whole picture is used, not just the busiest corner."""
    cells = {}
    for k in kps:
        c = (int(k.pt[0] * cols / w), int(k.pt[1] * rows / h))
        cells.setdefault(c, []).append(k)
    out = []
    for v in cells.values():
        v.sort(key=lambda k: -k.response)
        out += v[:per]
    return out


def decode_depth(png: bytes):
    import cv2
    return cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED)


def depth_at(D, uv, near=0.25, far=6.0):
    """Depth in metres at each pixel (in D's pixels), from the 3x3 around it; NaN where unsure."""
    h, w = D.shape
    u = np.clip(np.round(uv[:, 0]).astype(int), 1, w - 2)
    v = np.clip(np.round(uv[:, 1]).astype(int), 1, h - 2)
    win = np.stack([D[v + dv, u + du] for dv in (-1, 0, 1) for du in (-1, 0, 1)], axis=1).astype(np.float32)
    win[win == 0] = np.nan
    with np.errstate(all="ignore"):
        med = np.nanmedian(win, axis=1)
        spread = (np.nanmax(win, axis=1) - np.nanmin(win, axis=1)) / med
        ok = (np.sum(~np.isnan(win), axis=1) >= 6) & (spread < 0.06)
    z = med / 1000.0
    z[~ok | (z < near) | (z > far)] = np.nan
    return z


def cloud(D, rgb, K, R_wc, p_wc, stride=2, near=0.25, far=4.5):
    """A keyframe's depth as coloured world points, without the "flying pixels" along depth edges."""
    import cv2
    Df = D.astype(np.float32)
    big = Df.copy()
    big[big == 0] = 65535
    mx = cv2.dilate(Df, np.ones((3, 3), np.uint8))
    mn = cv2.erode(big, np.ones((3, 3), np.uint8))
    good = (D > 0) & ((mx - mn) < 0.04 * Df)
    vs, us = np.mgrid[0:D.shape[0]:stride, 0:D.shape[1]:stride]
    vs, us = vs.ravel(), us.ravel()
    keep = good[vs, us]
    vs, us = vs[keep], us[keep]
    z = Df[vs, us] / 1000.0
    m = (z > near) & (z < far)
    vs, us, z = vs[m], us[m], z[m]
    x = (us - K[0, 2]) / K[0, 0] * z
    y = (vs - K[1, 2]) / K[1, 1] * z
    P = np.stack([x, y, z], axis=1) @ R_wc.T + p_wc
    C = rgb[vs, us][:, ::-1]  # BGR -> RGB
    return P, C


def voxel(P, C, size, min_count=1):
    if not len(P):
        return P, C
    k = np.floor(P / size).astype(np.int64)
    _, inv, cnt = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    n = len(cnt)
    Ps = np.stack([np.bincount(inv, P[:, i], n) for i in range(3)], axis=1) / cnt[:, None]
    Cs = np.stack([np.bincount(inv, C[:, i].astype(float), n) for i in range(3)], axis=1) / cnt[:, None]
    m = cnt >= min_count
    return Ps[m], Cs[m].astype(np.uint8)


# ------------------------------------------------------------------------------------------ geometry


def solve_translation(R_cw, Xw, xn, iters=100, thr=0.004, rng=None):
    """Camera translation with the rotation known: from 3D points and their normalised image rays. RANSAC."""
    if len(Xw) < 3:
        return None, np.zeros(len(Xw), bool)
    rng = rng or np.random.default_rng(0)
    Y = Xw @ R_cw.T
    rays = np.c_[xn, np.ones(len(xn))]

    def fit(idx):
        r = rays[idx]
        A = np.zeros((3 * len(idx), 3))
        S = np.zeros((len(idx), 3, 3))
        S[:, 0, 1], S[:, 0, 2], S[:, 1, 0] = -r[:, 2], r[:, 1], r[:, 2]
        S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = -r[:, 0], -r[:, 1], r[:, 0]
        A[:] = S.reshape(-1, 3)
        b = -np.cross(r, Y[idx]).reshape(-1)
        return np.linalg.lstsq(A, b, rcond=None)[0]

    def errs(t):
        Z = Y + t
        with np.errstate(all="ignore"):
            e = np.linalg.norm(Z[:, :2] / Z[:, 2:3] - xn, axis=1)
        e[Z[:, 2] <= 0.05] = np.inf
        return e

    best, best_inl = None, np.zeros(len(Xw), bool)
    for _ in range(iters):
        idx = rng.choice(len(Xw), 2, replace=False)
        t = fit(idx)
        inl = errs(t) < thr
        if inl.sum() > best_inl.sum():
            best, best_inl = t, inl
    if best is None or best_inl.sum() < 3:
        return None, best_inl
    t = fit(np.flatnonzero(best_inl))
    return t, errs(t) < thr


# ------------------------------------------------------------------------------------------ SLAM


class Keyframe:
    def __init__(self, n, t, R_wc, p_wc, Xw, des):
        self.n, self.t, self.R_wc, self.p_wc, self.Xw, self.des = n, t, R_wc, p_wc, Xw, des


class Slam:
    LOCAL_KFS = 5          # keyframes whose points the next frame is matched against
    MIN_INLIERS = 20

    def __init__(self, K640, imu, depth, args):
        import cv2
        self.cv2 = cv2
        self.K = K640.copy()
        self.K[:2] *= FEAT_W / 640.0     # the features' pixels
        self.Kinv = np.linalg.inv(self.K)
        self.K640 = K640
        self.imu = imu
        self.dt_ = np.array([d[0] for d in depth])
        self.depth = depth
        self.a = args
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.kfs = []
        self.R_wc = self.p_wc = None
        self.v = np.zeros(3)
        self.t_prev = None
        self.lost_for = 0
        self.rng = np.random.default_rng(0)
        self.diag = None       # last frame's (IMU-vs-vision rotation °, jump m, inliers), when PnP found a pose

    def depth_near(self, t, tol):
        i = int(np.searchsorted(self.dt_, t))
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.dt_) and abs(self.dt_[j] - t) <= tol:
                if best is None or abs(self.dt_[j] - t) < abs(self.dt_[best] - t):
                    best = j
        return None if best is None else decode_depth(self.depth[best][1])

    def initial_rotation(self, t):
        """Camera-to-world rotation at the start: world z up (from the IMU's gravity), x along the camera's view."""
        down = self.imu.down_cam(t) if self.imu else None
        if down is None:
            down = R_BC_DEFAULT.T @ np.array([0.0, 0.0, -1.0])
        z = -down / np.linalg.norm(down)
        f = np.array([0.0, 0.0, 1.0])
        x = f - np.dot(f, z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return np.stack([x, y, z])  # rows: world axes seen in the camera frame

    def make_kf(self, t, pts, des, D):
        z = depth_at(D, pts * (640.0 / FEAT_W))
        ok = ~np.isnan(z)
        if ok.sum() < 30:
            return None
        rays = (np.c_[pts[ok], np.ones(ok.sum())] @ self.Kinv.T)
        Xc = rays * z[ok, None]
        kf = Keyframe(len(self.kfs), t, self.R_wc.copy(), self.p_wc.copy(), Xc @ self.R_wc.T + self.p_wc, des[ok])
        self.kfs.append(kf)
        return kf

    def track(self, t, pts, des):
        """One frame. Returns (mode, inliers, new keyframe or None, depth image if a keyframe was made)."""
        if self.R_wc is None:  # start at the first frame with depth taken at the same moment
            D = self.depth_near(t, self.a.sync)
            if D is None:
                return "waiting", 0, None, None
            self.R_wc, self.p_wc, self.t_prev = self.initial_rotation(t), np.zeros(3), t
            kf = self.make_kf(t, pts, des, D)
            if kf is None:
                self.R_wc = None
                return "waiting", 0, None, None
            return "start", 0, kf, D

        dt = max(t - self.t_prev, 1e-3)
        dR = self.imu.delta_cam(self.t_prev, t) if self.imu else np.eye(3)
        R_pred = self.R_wc @ dR
        p_pred = self.p_wc + self.v * dt

        # match against the local map, keep matches that land near where the prediction puts them
        local = self.kfs[-self.LOCAL_KFS:]
        Xw = np.concatenate([k.Xw for k in local])
        Dm = np.concatenate([k.des for k in local])
        mode, inl_n = "imu", 0
        R_new, p_new = R_pred, p_pred
        self.diag = None
        if len(des) >= 8 and len(Dm) >= 8:
            knn = self.bf.knnMatch(des, Dm, k=2)
            q, tr = [], []
            for m in knn:
                if len(m) == 2 and m[0].distance < 0.8 * m[1].distance and m[0].distance < 64:
                    q.append(m[0].queryIdx)
                    tr.append(m[0].trainIdx)
            q, tr = np.array(q, int), np.array(tr, int)
            if len(q):
                R_cw_p = R_pred.T
                Y = (Xw[tr] - p_pred) @ R_cw_p.T
                front = Y[:, 2] > 0.1
                proj = np.full((len(q), 2), np.inf)
                proj[front] = (Y[front] @ self.K.T)[:, :2] / Y[front, 2:3]
                gate = 60 + 40 * min(self.lost_for, 10)
                near = np.linalg.norm(proj - pts[q], axis=1) < gate
                q, tr = q[near], tr[near]
            if len(q) >= 8:
                obj, img = Xw[tr].astype(np.float64), pts[q].astype(np.float64)
                # SQPNP needs no starting guess (ITERATIVE with one can run off to nonsense inside RANSAC)
                ok, rvec, tvec, inl = self.cv2.solvePnPRansac(
                    obj, img, self.K, None, iterationsCount=200, reprojectionError=3.0, confidence=0.999,
                    flags=self.cv2.SOLVEPNP_SQPNP)
                n_inl = 0 if inl is None else len(inl)
                if ok and n_inl >= self.MIN_INLIERS:
                    inl = inl.ravel()
                    rvec, tvec = self.cv2.solvePnPRefineLM(obj[inl], img[inl], self.K, None, rvec, tvec)
                    R_vis = rodrigues(rvec).T
                    p_vis = -R_vis @ tvec.ravel()
                    off = angle_deg(R_pred.T @ R_vis)
                    jump = np.linalg.norm(p_vis - p_pred)
                    self.diag = (off, float(jump), n_inl, rotvec(dR), rotvec(self.R_wc.T @ R_vis))
                    if off < (8.0 if self.imu else 25.0) and jump < 0.15 + 1.5 * dt:
                        mode, inl_n = "visual", n_inl
                        R_new = slerp_R(R_vis, R_pred, self.a.imu_weight if self.imu else 0.0)
                        p_new = p_vis
                        if self.imu:  # translation again, for the blended rotation
                            xn = (np.c_[img[inl], np.ones(len(inl))] @ self.Kinv.T)[:, :2]
                            tt, _ = solve_translation(R_new.T, obj[inl], xn, iters=30, rng=self.rng)
                            if tt is not None:
                                p_new = -R_new @ tt
                if mode != "visual" and self.imu:  # too few for a full pose: trust the IMU's rotation, solve the rest
                    xn = (np.c_[img, np.ones(len(img))] @ self.Kinv.T)[:, :2]
                    tt, inl2 = solve_translation(R_pred.T, obj, xn, rng=self.rng)
                    if tt is not None and inl2.sum() >= 8:
                        p_try = -R_pred @ tt
                        if np.linalg.norm(p_try - p_pred) < 0.15 + 1.5 * dt:
                            mode, inl_n, p_new = "imu+visual", int(inl2.sum()), p_try

        # gravity: the IMU knows where down is; nudge the estimate toward it (stops roll/pitch drift)
        down = self.imu.down_cam(t) if self.imu else None
        if down is not None:
            est = R_new.T @ np.array([0.0, 0.0, -1.0])
            R_new = R_new @ align(est, down, self.a.gravity_gain).T

        if mode == "imu":
            self.lost_for += 1
            self.v *= 0.8
            p_new = self.p_wc + self.v * dt
        else:
            self.lost_for = 0
            self.v = 0.6 * self.v + 0.4 * (p_new - self.p_wc) / dt
        self.R_wc, self.p_wc, self.t_prev = R_new, p_new, t

        # a new keyframe when the view has moved on (or tracking is weak), from a frame with matching depth
        last = self.kfs[-1]
        moved = np.linalg.norm(self.p_wc - last.p_wc) > self.a.kf_dist \
            or angle_deg(last.R_wc.T @ self.R_wc) > self.a.kf_angle
        weak = mode != "visual" or inl_n < 80
        kf, D = None, None
        if moved or weak:
            D = self.depth_near(t, self.a.sync if not (weak and self.lost_for > 3) else 0.04)
            if D is not None:
                kf = self.make_kf(t, pts, des, D)
        return mode, inl_n, kf, D


# ------------------------------------------------------------------------------------------ output


def write_ply(path, P, C):
    data = np.empty(len(P), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                   ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    data["x"], data["y"], data["z"] = P[:, 0], P[:, 1], P[:, 2]
    data["red"], data["green"], data["blue"] = C[:, 0], C[:, 1], C[:, 2]
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(P)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        f.write(data.tobytes())


MODE_COLOUR = {"visual": [40, 200, 90], "imu+visual": [240, 190, 40], "imu": [230, 60, 50], "start": [40, 200, 90]}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("rrd", help="a teleop recording with colour video and depth")
    ap.add_argument("--no-viewer", action="store_true", help="don't open Rerun, just write the files")
    ap.add_argument("--realtime", action="store_true", help="play at the speed it was recorded, not as fast as it can")
    ap.add_argument("--imu", choices=["auto", "oak", "bno", "none"], default="auto",
                    help="which IMU to use (auto: the OAK's if the recording has it, else the board's BNO055)")
    ap.add_argument("--imu-lag", type=float, default=0.03,
                    help="s the BNO055's samples arrive after they were true (default 0.03)")
    ap.add_argument("--imu-weight", type=float, default=0.3,
                    help="0-1: how much of each frame's rotation comes from the IMU instead of vision (default 0.3)")
    ap.add_argument("--gravity-gain", type=float, default=0.03, help="how fast roll/pitch are pulled to gravity")
    ap.add_argument("--kf-dist", type=float, default=0.25, help="m moved before a new keyframe (default 0.25)")
    ap.add_argument("--kf-angle", type=float, default=12.0, help="° turned before a new keyframe (default 12)")
    ap.add_argument("--sync", type=float, default=0.012,
                    help="s: how close in time a keyframe's depth and colour must be (default 0.012)")
    ap.add_argument("--voxel", type=float, default=0.03, help="m: map point spacing (default 0.03)")
    ap.add_argument("--cam-xyz", type=float, nargs=3, default=None,
                    help="camera position on the rover, m (x fwd, y left, z up), if the recording doesn't say")
    ap.add_argument("--out", help="output prefix (default: next to the recording)")
    a = ap.parse_args()

    import rerun as rr
    import rerun.blueprint as rrb

    t_load = time.monotonic()
    print(f"reading {a.rrd} ...", flush=True)
    d = load(a.rrd)
    if not d["video"]:
        sys.exit("this recording has no colour video: SLAM needs it (record with video on)")
    if not d["depth"]:
        sys.exit("this recording has no depth: SLAM needs it (record with depth on)")
    if d["K"] is None:
        sys.exit("this recording has no camera pinhole (world/rover/camera)")
    K640 = d["K"]
    if d["res"] and d["res"] != (640, 360):
        K640 = K640.copy()
        K640[0] *= 640 / d["res"][0]
        K640[1] *= 360 / d["res"][1]
    R_bc = d["mount_R"] if d["mount_R"] is not None else R_BC_DEFAULT
    cam_xyz = np.array(a.cam_xyz) if a.cam_xyz else d["mount_t"] if d["mount_t"] is not None else CAM_XYZ_DEFAULT
    mount_note = "from the recording" if d["mount_R"] is not None else "default (not in this recording)"

    imu = None
    want = a.imu
    if want in ("auto", "oak") and len(d["gyro"]) > 100:
        R_ci = oak_imu_to_cam(d["calib"]) if d["calib"] else None
        if R_ci is not None:
            imu = OakImu(d["gyro"], d["acc"], R_ci)
        elif want == "oak":
            sys.exit("the OAK's IMU-to-camera rotation isn't in this recording's calibration")
    if imu is None and want in ("auto", "bno") and len(d["bno"]) > 10:
        imu = BnoImu(d["bno"], R_bc, a.imu_lag)
    if want == "oak" and not isinstance(imu, OakImu):
        sys.exit("this recording has no OAK IMU data")

    span = d["video"][-1][0] - d["video"][0][0]
    print(f"  {len(d['video'])} video frames, {len(d['depth'])} depth frames over {span:.1f} s "
          f"({time.monotonic() - t_load:.1f} s to read)")
    print(f"  IMU: {imu.name if imu else 'none'}; camera mount {mount_note}: {np.round(cam_xyz, 3).tolist()} m")

    base = a.out or os.path.splitext(a.rrd)[0]
    out_rrd, out_ply, out_csv = base + "_slam.rrd", base + "_map.ply", base + "_trajectory.csv"

    bp = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(origin="world", name="3D map and path"),
            rrb.Vertical(
                rrb.Spatial2DView(origin="world/rover/camera", name="Camera"),
                rrb.TimeSeriesView(origin="slam", name="Tracking (matched points)"),
                row_shares=[3, 2]),
            column_shares=[3, 1]),
        collapse_panels=True)
    rr.init("ugv_vslam")
    sinks = [rr.FileSink(out_rrd)]
    if not a.no_viewer:
        rr.spawn(connect=False, memory_limit="50%")
        sinks.insert(0, rr.GrpcSink())
    rr.set_sinks(*sinks, default_blueprint=bp)

    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    rr.log("world/rover/body", rr.Boxes3D(half_sizes=[[0.2, 0.15, 0.06]], centers=[[0, 0, 0.06]],
                                          colors=[[255, 138, 0]], fill_mode="solid"), static=True)
    rr.log("world/rover/dot", rr.Points3D([[0, 0, 0.2]], radii=0.07, colors=[[230, 30, 40]]), static=True)
    rr.log("world/rover/camera", rr.Transform3D(translation=cam_xyz, mat3x3=R_bc), static=True)
    rr.log("world/rover/camera", rr.Pinhole(image_from_camera=K640, resolution=[640, 360],
                                            camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.4),
           static=True)
    rr.log("slam/inliers", rr.SeriesLines(names=["matched points"], colors=[[40, 200, 90]]), static=True)
    rr.log("slam/mode", rr.SeriesPoints(names=["tracking: 2 vision, 1 vision+IMU, 0 IMU only"]), static=True)

    slam = Slam(K640, imu, d["depth"], a)
    R_cb = R_bc.T
    path, rows, map_P, map_C = [], [], [], []
    counts = {"visual": 0, "imu+visual": 0, "imu": 0}
    blurry = 0
    t0_wall, t0_rec = time.monotonic(), d["video"][0][0]
    last_mode = None
    for n, (t, pts, des, small, sharp) in enumerate(Frames(d["video"])):
        if a.realtime:
            ahead = (t - t0_rec) - (time.monotonic() - t0_wall)
            if ahead > 0:
                time.sleep(ahead)
        mode, inl, kf, D = slam.track(t, pts, des)
        if mode == "waiting":
            continue
        counts[mode if mode != "start" else "visual"] += 1
        blurry += sharp < 30
        R_wc, p_wc = slam.R_wc, slam.p_wc
        R_wb = R_wc @ R_cb
        p_wb = p_wc - R_wb @ cam_xyz

        rr.set_time("time", timestamp=t)
        rr.log("world/rover", rr.Transform3D(translation=p_wb, mat3x3=R_wb))
        ok, jpg = slam.cv2.imencode(".jpg", small, [slam.cv2.IMWRITE_JPEG_QUALITY, 80])
        rr.log("world/rover/camera/image", rr.EncodedImage(contents=jpg.tobytes(), media_type="image/jpeg"))
        path.append(p_wb + [0, 0, 0.2])
        rr.log("world/path", rr.LineStrips3D([np.array(path)], radii=0.015, colors=[[230, 30, 40]]))
        rr.log("slam/inliers", rr.Scalars(inl))
        rr.log("slam/mode", rr.Scalars({"visual": 2, "imu+visual": 1, "imu": 0, "start": 2}[mode]))
        if mode != last_mode and mode in ("imu", "visual") and last_mode is not None:
            rr.log("slam/log", rr.TextLog("lost vision, carried by the IMU" if mode == "imu"
                                          else "tracking again", level="WARN" if mode == "imu" else "INFO"))
        last_mode = mode
        if kf is not None:
            P, C = cloud(D, small, K640, kf.R_wc, kf.p_wc)
            P, C = voxel(P, C, a.voxel)
            map_P.append(P)
            map_C.append(C)
            rr.log(f"world/map/kf{kf.n:04d}", rr.Points3D(P, colors=C, radii=a.voxel * 0.45))
            rr.log("world/keyframes", rr.Points3D([k.p_wc for k in slam.kfs], radii=0.025, colors=[[90, 160, 255]]))
        q = R_to_quat(R_wb)
        rows.append([f"{t:.4f}", *(f"{v:.4f}" for v in p_wb), *(f"{v:.5f}" for v in q), mode, inl])
        if n % 50 == 0:
            print(f"  {t - t0_rec:6.1f} s  {len(slam.kfs):4d} keyframes  {mode:10s} {inl:4d} matched  "
                  f"at ({p_wb[0]:+.2f}, {p_wb[1]:+.2f}, {p_wb[2]:+.2f}) m", flush=True)

    if not rows:
        sys.exit("never started: no frame had depth taken at the same moment (try --sync 0.03)")
    P, C = voxel(np.concatenate(map_P), np.concatenate(map_C), a.voxel, min_count=2)
    write_ply(out_ply, P, C)
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "x", "y", "z", "qx", "qy", "qz", "qw", "tracking", "matched"])
        w.writerows(rows)
    pts = np.array(path)
    length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()) if len(pts) > 1 else 0.0
    total = sum(counts.values())
    print(f"\ndone in {time.monotonic() - t0_wall:.0f} s: {total} frames, {len(slam.kfs)} keyframes")
    print(f"  tracking: vision {100 * counts['visual'] / total:.0f}%, vision+IMU "
          f"{100 * counts['imu+visual'] / total:.0f}%, IMU only {100 * counts['imu'] / total:.0f}%"
          f"   ({blurry} blurry frames)")
    print(f"  path {length:.1f} m; ended {np.linalg.norm(pts[-1] - pts[0]):.2f} m from the start")
    print(f"  map: {len(P)} points ({a.voxel * 100:.0f} cm), seen from at least 2 keyframes")
    print(f"  wrote {out_rrd}\n        {out_ply}\n        {out_csv}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Makes vio_euroc_24.npz for fg/24_gtsam_vio_exercises.ipynb.

REAL DATA, derived from the EuRoC MAV dataset, MH_01_easy (Burri et al., IJRR 2016): 60 s of the flight, starting
40 s in. Images are rectified with the dataset's calibration, corners are tracked with OpenCV's KLT (left to left,
then left to right), and every 5th frame (4 Hz) is kept as a keyframe. The file holds the keyframe stamps [ns], one
row per observation (keyframe, feature id, u_left, u_right, v), the rectified intrinsics, the baseline and the pose
of the rectified left camera in the IMU frame. No images and no ground truth.

    python make_vio_euroc_24.py <path to MH_01_easy>      (numpy, opencv, pyyaml; CPU, ~1 minute)
"""
import sys
from pathlib import Path
import numpy as np, cv2, yaml
cv2.setNumThreads(2)
A = Path(sys.argv[1]) / 'mav0'                      # the EuRoC MH_01_easy folder with the images
C = Path(__file__).resolve().parents[3] / 'data/euroc/MH_01_easy/mav0'   # calibration, from this repo
def cam(i):
    y = yaml.safe_load(open(C / f'cam{i}/sensor.yaml'))
    fu, fv, cu, cv = y['intrinsics']; return np.array([[fu, 0, cu], [0, fv, cv], [0, 0, 1.0]]), np.array(y['distortion_coefficients']), np.array(y['T_BS']['data']).reshape(4, 4)
K0, D0, T0 = cam(0); K1, D1, T1 = cam(1)
T10 = np.linalg.inv(T1) @ T0                       # cam0 -> cam1
R0, R1, P0, P1, *_ = cv2.stereoRectify(K0, D0, K1, D1, (752, 480), T10[:3, :3], T10[:3, 3], flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
f, cx, cy = P0[0, 0], P0[0, 2], P0[1, 2]; base = -P1[0, 3] / P1[0, 0]
TBr = T0.copy(); TBr[:3, :3] = T0[:3, :3] @ R0.T    # rectified left camera in the body (IMU) frame
m0 = cv2.initUndistortRectifyMap(K0, D0, R0, P0, (752, 480), cv2.CV_32FC1); m1 = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (752, 480), cv2.CV_32FC1)
names = sorted(p.name for p in (A / 'cam0/data').iterdir())
rd = lambda c, n, m: cv2.remap(cv2.imread(str(A / c / 'data' / n), 0), *m, cv2.INTER_LINEAR)
start, nframes = 800, 1201                         # 40 s in (the flight has begun), 60 s long
lk = dict(winSize=(21, 21), maxLevel=3)
def track(a, b, p, init=None):
    q, s, _ = cv2.calcOpticalFlowPyrLK(a, b, p, None, **lk); back, s2, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None, **lk)
    ok = (s.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm((back - p).reshape(-1, 2), axis=1) < 0.7)
    q2 = q.reshape(-1, 2); ok &= (q2[:, 0] > 2) & (q2[:, 0] < 749) & (q2[:, 1] > 2) & (q2[:, 1] < 477)
    return q, ok
pts = np.zeros((0, 1, 2), np.float32); ids = np.zeros(0, int); nxt = 0; prev = None; obs = []; kt = []
for k in range(start, start + nframes):
    if k >= len(names): break
    L = rd('cam0', names[k], m0)
    if prev is not None and len(pts):
        q, ok = track(prev, L, pts); pts, ids = q[ok], ids[ok]
    if (k - start) % 5 == 0:
        mask = np.full(L.shape, 255, np.uint8)
        for p in pts.reshape(-1, 2): cv2.circle(mask, (int(p[0]), int(p[1])), 25, 0, -1)
        new = cv2.goodFeaturesToTrack(L, max(0, 120 - len(pts)), 0.01, 25, mask=mask) if len(pts) < 120 else None
        if new is not None:
            pts = np.concatenate([pts, new]); ids = np.r_[ids, np.arange(nxt, nxt + len(new))]; nxt += len(new)
        Rimg = rd('cam1', names[k], m1); q, ok = track(L, Rimg, pts)
        uL, uR = pts.reshape(-1, 2), q.reshape(-1, 2)
        ok &= (np.abs(uL[:, 1] - uR[:, 1]) < 1.0) & (uL[:, 0] - uR[:, 0] > 1.0)
        fi = len(kt); kt.append(int(names[k][:-4]))
        obs += [(fi, i, a[0], b[0], 0.5 * (a[1] + b[1])) for i, a, b, o in zip(ids, uL, uR, ok) if o]
    prev = L
obs = np.array(obs)
# keep features seen in at least 3 keyframes
u, c = np.unique(obs[:, 1], return_counts=True); obs = obs[np.isin(obs[:, 1], u[c >= 3])]
dst = Path(__file__).resolve().parent / 'vio_euroc_24.npz'
np.savez_compressed(dst, t_ns=np.array(kt, np.int64), obs_frame=obs[:, 0].astype(np.int16), obs_id=obs[:, 1].astype(np.int32), obs_uLuRv=obs[:, 2:].astype(np.float32),
         K=np.array([f, f, cx, cy]), baseline=base, T_BC=TBr)
print(len(kt), len(obs), len(np.unique(obs[:, 1])), np.bincount(obs[:, 0].astype(int)).min(), f, base)

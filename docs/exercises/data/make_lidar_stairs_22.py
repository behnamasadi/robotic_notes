#!/usr/bin/env python3
"""Makes lidar_stairs_22.npz for fg/22_gtsam_lidar_slam_exercises.ipynb and fg/23_gtsam_lidar_inertial_exercises.ipynb.

REAL DATA, derived from the Newer College Dataset 2021 (Ouster OS0-128), collection 1, "stairs" (Ramezani et al.,
Zhang et al., Oxford Robotics Institute; CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/).
This derived file is shared under the same licence. It holds: keyframe stamps (every 5th scan), the relative poses
this script measures with its own point-to-plane ICP between keyframes and for loop-closure candidates (with each
registration's 6x6 J^T J), the Ouster IMU samples, and a few downsampled scans. No ground truth: the notebooks read
gt-nc-stairs.csv from disk or fetch it from the dataset's page.

    python make_lidar_stairs_22.py <2021-07-01-10-40-50_0-stairs.bag>      (numpy, scipy, rosbags; CPU, ~1 minute)
"""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

BAG = sys.argv[1]
ts = get_typestore(Stores.ROS1_NOETIC)
scans, stamps, times, imu = [], [], [], []
k = 0
with Reader(BAG) as r:
    con = [c for c in r.connections if c.topic in ('/os_cloud_node/points', '/os_cloud_node/imu')]
    for c, t, raw in r.messages(connections=con):
        m = ts.deserialize_ros1(raw, c.msgtype)
        st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if c.topic.endswith('imu'):
            imu.append([st, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]); continue
        if k % 5 == 0:
            off = {f.name: (f.offset, f.datatype) for f in m.fields}
            buf = m.data.reshape(-1, m.point_step)
            get = lambda n, d: np.frombuffer(buf[:, off[n][0]:off[n][0] + np.dtype(d).itemsize].tobytes(), d)
            P = np.c_[get('x', '<f4'), get('y', '<f4'), get('z', '<f4')]
            T = get('t', '<u4') * 1e-9
            d = np.linalg.norm(P, axis=1)
            keep = (d > 0.6) & (d < 30)
            scans.append(P[keep].astype(np.float32)); times.append(T[keep].astype(np.float32)); stamps.append(st)
        k += 1
imu = np.array(imu); st = np.array(stamps); off = np.r_[0, np.cumsum([len(s) for s in scans])]
Pa, Ta = np.concatenate(scans), np.concatenate(times)
it, gyr = imu[:, 0], imu[:, 1:4]
bg = gyr[it < it[0] + 1.0].mean(0)
# gyro orientation track
Rg = [np.eye(3)]
for k in range(len(it) - 1):
    Rg.append(Rg[-1] @ Rot.from_rotvec((gyr[k] - bg) * (it[k + 1] - it[k])).as_matrix())
rv = Rot.from_matrix(np.array(Rg))
sl = Slerp(it, rv)
Rat = lambda t: sl(np.clip(t, it[0], it[-1]))
def voxel(P, v):
    _, i = np.unique(np.floor(P / v).astype(np.int64), axis=0, return_index=True)
    return P[np.sort(i)]
def scan(k):
    P, T = Pa[off[k]:off[k + 1]].astype(float), Ta[off[k]:off[k + 1]]
    tb = np.round(T * 200) / 200
    out = np.empty_like(P); R0 = Rat(st[k]).as_matrix()
    for u in np.unique(tb):
        m = tb == u
        out[m] = P[m] @ (R0.T @ Rat(st[k] + u).as_matrix()).T
    return voxel(out, 0.12)
def normals(P):
    tree = cKDTree(P); _, nb = tree.query(P, 12)
    Q = P[nb] - P[nb].mean(1, keepdims=True)
    w, V = np.linalg.eigh(np.einsum('nki,nkj->nij', Q, Q))
    return tree, V[:, :, 0], w[:, 0] / np.maximum(w[:, 1], 1e-12) < 0.2
def skew(a):
    S = np.zeros((len(a), 3, 3)); S[:, 0, 1], S[:, 0, 2], S[:, 1, 0], S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = -a[:, 2], a[:, 1], a[:, 2], -a[:, 0], -a[:, 1], a[:, 0]
    return S
def icp(src, tgt, tree, N, good, R, t, iters=40):
    for itn in range(iters):
        gate = 1.0 if itn < 5 else (0.4 if itn < 12 else 0.2)
        q = src @ R.T + t
        dist, j = tree.query(q, 1, distance_upper_bound=gate)
        m = np.isfinite(dist); m[m] &= good[j[m]]
        n = N[j[m]]; r = np.einsum('ni,ni->n', n, q[m] - tgt[j[m]])
        # right perturbation in the source frame: R Exp(w), t + R v   (GTSAM Pose3 order: rotation, translation)
        nb = n @ R
        J = np.c_[np.cross(src[m], nb), nb]
        w = np.where(np.abs(r) < 0.05, 1.0, 0.05 / np.maximum(np.abs(r), 1e-12))
        H = J.T @ (J * w[:, None]); g = J.T @ (w * r)
        dx = -np.linalg.solve(H + 1e-6 * np.eye(6), g)
        t = t + R @ dx[3:]; R = R @ Rot.from_rotvec(dx[:3]).as_matrix()
        if itn > 12 and np.linalg.norm(dx) < 1e-4: break
    rms = float(np.sqrt(np.mean(r ** 2))); frac = float(m.sum()) / len(src)
    return R, t, H, rms, frac, int(m.sum())
n = len(st)
S = [scan(k) for k in range(n)]                       # deskewed with the gyro (rotation only), 12 cm voxels
pre = [normals(s) for s in S]

# 1. odometry against a map of the last six keyframes (used only to propose loop closures)
Rw, pw, prev = [np.eye(3)], [np.zeros(3)], np.zeros(3)
for k in range(1, n):
    M = voxel(np.vstack([S[i] @ Rw[i].T + pw[i] for i in range(k - 1, max(0, k - 6) - 1, -1)]), 0.1)
    M = (M - pw[k - 1]) @ Rw[k - 1]
    R, t, *_ = icp(S[k], M, *normals(M), Rat(st[k - 1]).as_matrix().T @ Rat(st[k]).as_matrix(), prev)
    prev = t
    pw.append(pw[-1] + Rw[-1] @ t); Rw.append(Rw[-1] @ R)

# 2. scan-to-scan registrations: the pose of keyframe j in the frame of keyframe i
def reg(j, i, R0, t0):
    return icp(S[j], S[i], *pre[i], R0, t0)
s2s, prev = [], np.zeros(3)
for k in range(1, n):
    s2s.append(reg(k, k - 1, Rat(st[k - 1]).as_matrix().T @ Rat(st[k]).as_matrix(), prev)); prev = s2s[-1][1]

# 3. loop-closure candidates: keyframes at least 20 s apart and within 1.5 m by the odometry
loops = []
for j in range(40, n, 2):
    c = sorted((i for i in range(0, j - 39) if np.linalg.norm(pw[j] - pw[i]) < 1.5), key=lambda i: np.linalg.norm(pw[j] - pw[i]))
    for i in c[:2]:
        loops.append((i, j) + reg(j, i, Rw[i].T @ Rw[j], Rw[i].T @ (pw[j] - pw[i])))

# 4. a few scans for the exercise that writes the registration as a GTSAM factor
rng, demo = np.random.default_rng(0), {}
i_loop, j_loop = loops[len(loops) // 2][:2]
for name, k in (("a", 10), ("b", 11), ("la", i_loop), ("lb", j_loop)):
    tree, N, good = pre[k]
    idx = np.sort(rng.choice(np.flatnonzero(good), 1500, replace=False))
    demo[f"scan_{name}"], demo[f"normals_{name}"] = S[k][idx].astype(np.float32), N[idx].astype(np.float32)

pick = lambda L, a: np.array([x[a] for x in L])
dst = Path(__file__).resolve().parent / "lidar_stairs_22.npz"
np.savez_compressed(dst, stamps=st, demo_pairs=np.array([[10, 11], [i_loop, j_loop]]), **demo,
    s2s_R=pick(s2s, 0), s2s_t=pick(s2s, 1), s2s_H=pick(s2s, 2), s2s_rms=pick(s2s, 3), s2s_frac=pick(s2s, 4), s2s_m=pick(s2s, 5),
    lp_ij=np.array([x[:2] for x in loops]), lp_R=pick(loops, 2), lp_t=pick(loops, 3), lp_H=pick(loops, 4), lp_rms=pick(loops, 5),
    lp_frac=pick(loops, 6), lp_m=pick(loops, 7), imu_t=imu[:, 0], imu_gyro=imu[:, 1:4].astype(np.float32), imu_acc=imu[:, 4:7].astype(np.float32))
print(dst, f"{dst.stat().st_size / 1e3:.0f} kB,", n, "keyframes,", len(loops), "loop candidates")

"""Helpers for the visual SLAM exercise notebooks. numpy only.

check(name, got, want, tol)
    Print "[ok] name: got   expected: want" (or "[MISMATCH] ...") and assert |got - want| <= tol, elementwise.

load_pair() -> types.SimpleNamespace with
    IA, IB    float64 HxW grey 0..255: the rectified cam0 pictures of the video (EuRoC MH_01_easy),
              frame A = image 1300, frame B = image 1304
    K         3x3 pinhole matrix of the rectified camera; f, cx, cy its entries
    depth     HxW float, metres, NaN where invalid: stereo depth of A's pixels, in A's camera frame
    R, t      reference pose, X_B = R @ X_A + t
    uA, uB    (N, 2) float pixel positions (column u, row v) of the ORB ratio-test matches, wrong ones included
    XA        (N, 3) 3D point of each uA in A's camera frame, NaN rows where there is no depth
    Read from data/vs_pair.npz next to this file (made by data/make_vs_pair.py).

load_indirect() -> types.SimpleNamespace with
    K         3x3 pinhole matrix of the rectified camera
    R, t      reference pose A -> B, X_B = R @ X_A + t
    R_pred, t_pred   the constant-velocity prediction of B's pose used by the video's prototype
    fastA     (n, 2) raw FAST corners of picture A, threshold 20 (column, row)
    kpA, kpB  (N, 2), (M, 2) ORB keypoint positions (column, row)
    octA, octB   (N,), (M,) int pyramid level of each keypoint
    desA, desB   (N, 32), (M, 32) uint8 ORB descriptors
    XA        (N, 3) 3D point of each A keypoint in A's camera frame, NaN rows where there is no stereo depth
    Read from data/vs_indirect.npz next to this file (made by data/make_vs_indirect.py).

project(K, X)          (N, 3) points in the camera frame -> (N, 2) pixels (u, v)
backproject(K, uv, z)  (N, 2) pixels and (N,) depths -> (N, 3) points in the camera frame
bilinear(I, uv)        (N,) values of I (indexed [row v, column u]) at (u, v); NaN outside the image
rotvec(w)              rotation vector (axis times angle, rad) -> 3x3 rotation matrix (Rodrigues)
grad(I)                (Ix, Iy), central differences along columns and rows, zeros on the border ring
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def check(name, got, want, tol):
    got_a, want_a = np.asarray(got, float), np.asarray(want, float)
    ok = bool(np.all(np.abs(got_a - want_a) <= tol))
    fmt = {"float_kind": lambda v: f"{v:.6g}"}
    show = lambda a: np.array2string(a, formatter=fmt, separator=", ")
    print(f"  [{'ok' if ok else 'MISMATCH'}] {name}: {show(got_a)}   expected: {show(want_a)}")
    assert ok, name


def load_pair():
    with np.load(Path(__file__).resolve().parent / "data" / "vs_pair.npz") as d:
        K = d["K"].astype(float)
        return SimpleNamespace(
            IA=d["IA"].astype(float), IB=d["IB"].astype(float), K=K,
            f=float(K[0, 0]), cx=float(K[0, 2]), cy=float(K[1, 2]),
            depth=d["depth"].astype(float), R=d["R"].astype(float), t=d["t"].astype(float),
            uA=d["uA"].astype(float), uB=d["uB"].astype(float), XA=d["XA"].astype(float))


def load_indirect():
    with np.load(Path(__file__).resolve().parent / "data" / "vs_indirect.npz") as d:
        out = {k: d[k].astype(float) for k in ("K", "R", "t", "R_pred", "t_pred", "fastA", "kpA", "kpB", "XA")}
        out.update(octA=d["octA"].astype(int), octB=d["octB"].astype(int), desA=d["desA"], desB=d["desB"])
    return SimpleNamespace(**out)


def project(K, X):
    X = np.asarray(X, float)
    return np.stack([K[0, 0] * X[:, 0] / X[:, 2] + K[0, 2], K[1, 1] * X[:, 1] / X[:, 2] + K[1, 2]], 1)


def backproject(K, uv, z):
    uv, z = np.asarray(uv, float), np.asarray(z, float)
    return np.stack([(uv[:, 0] - K[0, 2]) * z / K[0, 0], (uv[:, 1] - K[1, 2]) * z / K[1, 1], z], 1)


def bilinear(I, uv):
    uv = np.asarray(uv, float)
    u, v = uv[:, 0], uv[:, 1]
    H, W = I.shape
    ok = (u >= 0) & (v >= 0) & (u <= W - 1) & (v <= H - 1)
    uc, vc = np.where(ok, u, 0.0), np.where(ok, v, 0.0)
    x0, y0 = np.minimum(uc.astype(int), W - 2), np.minimum(vc.astype(int), H - 2)
    ax, ay = uc - x0, vc - y0
    val = (I[y0, x0] * (1 - ax) * (1 - ay) + I[y0, x0 + 1] * ax * (1 - ay)
           + I[y0 + 1, x0] * (1 - ax) * ay + I[y0 + 1, x0 + 1] * ax * ay)
    return np.where(ok, val, np.nan)


def rotvec(w):
    w = np.asarray(w, float)
    th = np.linalg.norm(w)
    if th < 1e-15:
        return np.eye(3)
    x, y, z = w / th
    S = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(th) * S + (1 - np.cos(th)) * S @ S


def grad(I):
    I = np.asarray(I, float)
    Ix, Iy = np.zeros_like(I), np.zeros_like(I)
    Ix[1:-1, 1:-1] = (I[1:-1, 2:] - I[1:-1, :-2]) / 2
    Iy[1:-1, 1:-1] = (I[2:, 1:-1] - I[:-2, 1:-1]) / 2
    return Ix, Iy

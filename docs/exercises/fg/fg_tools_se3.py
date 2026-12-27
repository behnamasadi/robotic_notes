"""Helpers for the 3-D pose graph of video 14 (Factor Graphs for SLAM): rotations, the residual of a measurement
between two 3-D poses, its two 6 x 6 blocks, plus, and the linear system as a sparse matrix. numpy and scipy only.

A pose is a position p (3 numbers, world frame) and a rotation R (3 x 3, body to world). The poses of a map are two
arrays, P (n, 3) and R (n, 3, 3). A measurement is a tuple e = (i, j, t, R_z, Omega): pose j seen from pose i is the
translation t and the rotation R_z; Omega is 6 x 6, translation first, then rotation.

    residual   r = [ R_i^T (p_j - p_i) - t ;  Log(R_z^T R_i^T R_j) ]          prediction minus measurement
    update     p + dp (world frame),  R Exp(dtheta) (a turn about the body's own axes)
"""
from pathlib import Path

import numpy as np

from fg_tools import data_dir

SPHERE = "sphere_bignoise_vertex3.g2o"


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0.0]])


def Exp3(th):
    """Capital Exp of SO(3): the rotation by the angle |th| about the axis th / |th| (Rodrigues)."""
    a = np.linalg.norm(th)
    if a < 1e-10:
        return np.eye(3) + skew(th)
    u = skew(th / a)
    return np.eye(3) + np.sin(a) * u + (1 - np.cos(a)) * u @ u


def Log3(R):
    """Capital Log of SO(3): the rotation vector of R."""
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    s_, c_ = np.linalg.norm(w), (np.trace(R) - 1) / 2
    a = np.arctan2(s_, c_)
    if s_ < 1e-10:
        if c_ > 0:
            return w
        A_ = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(A_)))
        return a * A_[:, k] / np.sqrt(A_[k, k])
    return a * w / s_


def Jr_inv(th):
    """Inverse of the right Jacobian of SO(3) (Sola, Deray & Atchuthan, (144))."""
    a = np.linalg.norm(th)
    S_ = skew(th)
    if a < 1e-6:
        return np.eye(3) + 0.5 * S_ + S_ @ S_ / 12
    return np.eye(3) + 0.5 * S_ + (1 / a ** 2 - (1 + np.cos(a)) / (2 * a * np.sin(a))) * S_ @ S_


def q2R(q):
    """Rotation matrix of a quaternion written (x, y, z, w), as in a g2o file."""
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load_sphere():
    """data/slam/sphere_bignoise_vertex3.g2o: P (n, 3), R (n, 3, 3) and the measurements (i, j, t, R_z, Omega)."""
    P, Rm, E = [], [], []
    for line in open(data_dir() / SPHERE):
        p = line.split()
        if p[0] == "VERTEX_SE3:QUAT":
            v = np.array(p[2:], float)
            P.append(v[:3])
            Rm.append(q2R(v[3:7]))
        elif p[0] == "EDGE_SE3:QUAT":
            v = np.array(p[3:], float)
            I6 = np.zeros((6, 6))
            I6[np.triu_indices(6)] = v[7:]
            I6 = I6 + I6.T - np.diag(np.diag(I6))
            E.append((int(p[1]), int(p[2]), v[:3], q2R(v[3:7]), I6))
    return np.array(P), np.array(Rm), E


def res3(P, R, e):
    i, j, t, Rz, _ = e
    return np.r_[R[i].T @ (P[j] - P[i]) - t, Log3(Rz.T @ R[i].T @ R[j])]


def jac3(P, R, e):
    """A = dr/d(pose i), B = dr/d(pose j), each 6 x 6 (position columns first, then rotation), and the residual."""
    i, j, t, Rz, _ = e
    r = res3(P, R, e)
    Ji = Jr_inv(r[3:])
    A, B = np.zeros((6, 6)), np.zeros((6, 6))
    A[:3, :3], A[:3, 3:], A[3:, 3:] = -R[i].T, skew(R[i].T @ (P[j] - P[i])), -Ji @ R[j].T @ R[i]
    B[:3, :3], B[3:, 3:] = R[i].T, Ji
    return A, B, r


def plus3(P, R, d):
    """Apply a step d (6 numbers per pose: dp, dtheta): p + dp and R Exp(dtheta)."""
    d = np.asarray(d).reshape(-1, 6)
    return P + d[:, :3], np.array([R[k] @ Exp3(d[k, 3:]) for k in range(len(R))])


def chi3(P, R, E):
    return float(sum(res3(P, R, e) @ e[4] @ res3(P, R, e) for e in E))


def linearize3(P, R, E, prior=1e6, damp=0.0):
    """Lambda (scipy sparse, 6n x 6n) and eta from four 6 x 6 blocks per measurement, a prior on pose 0, and the cost.
    damp: Levenberg-Marquardt's lambda, adds damp * diag(Lambda)."""
    import scipy.sparse as sp
    n, m = len(P), len(E)
    k6 = np.arange(6)
    rr, cc = np.repeat(k6, 6), np.tile(k6, 6)
    rows, cols, vals = np.empty((4 * m, 36), int), np.empty((4 * m, 36), int), np.empty((4 * m, 36))
    eta, chi = np.zeros(6 * n), 0.0
    for q, e in enumerate(E):
        i, j, Om = e[0], e[1], e[4]
        A, B, r = jac3(P, R, e)
        chi += r @ Om @ r
        AO, BO = A.T @ Om, B.T @ Om
        for s, (a, b, M) in enumerate(((i, i, AO @ A), (i, j, AO @ B), (j, i, BO @ A), (j, j, BO @ B))):
            rows[4 * q + s], cols[4 * q + s], vals[4 * q + s] = 6 * a + rr, 6 * b + cc, M.ravel()
        eta[6 * i:6 * i + 6] -= AO @ r
        eta[6 * j:6 * j + 6] -= BO @ r
    L = sp.coo_matrix((vals.ravel(), (rows.ravel(), cols.ravel())), shape=(6 * n, 6 * n)).tocsc()
    L = L + sp.diags(np.r_[np.full(6, float(prior)), np.zeros(6 * n - 6)])
    if damp > 0:
        L = L + damp * sp.diags(L.diagonal())
    return L.tocsc(), eta, float(chi)

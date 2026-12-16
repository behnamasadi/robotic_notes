"""Small shared helpers for the continuous-time series exercise notebooks (numpy only).

Notation is Barfoot's, "State Estimation for Robotics" (first-edition numbering): x(t) the state, x_check and
P_check the prior mean and covariance, Q the power spectral density of the white noise, Phi the transition function,
Q_k the noise collected over one interval, tau a query time.

    from ct_tools import check, leica, rw_kernel, gp_regress, expm, Qk_numeric, lifted, cv_Phi, cv_Qk

The exercises ask you to write most of these yourself first; the solutions use them to check.
"""
import os
from pathlib import Path

import numpy as np

FLY = (50.0, 180.0)      # the flying part of the Leica log [s from its first sample]
REST = (30.0, 38.0)      # the drone standing still [s]


def check(name, got, want, tol):
    """Print a value next to the expected one, and stop if they disagree."""
    got_a, want_a = np.asarray(got, float), np.asarray(want, float)
    ok = bool(np.all(np.abs(got_a - want_a) <= tol))
    with np.printoptions(precision=5, suppress=True, linewidth=140):
        print(f"  [{'ok' if ok else 'MISMATCH'}] {name}: {got_a}   expected: {want_a}")
    assert ok, name


def find_mav0():
    """EuRoC MH_01_easy/mav0: EUROC_MAV0 if set, else data/euroc/MH_01_easy/mav0 found by walking up."""
    if os.environ.get("EUROC_MAV0"):
        return Path(os.environ["EUROC_MAV0"])
    for p in [Path.cwd(), *Path.cwd().parents]:
        if (p / "data/euroc/MH_01_easy/mav0").is_dir():
            return p / "data/euroc/MH_01_easy/mav0"
    raise FileNotFoundError("set EUROC_MAV0 to the mav0 folder of EuRoC MH_01_easy")


def leica(window=None):
    """Leica prism positions: t [s from the first sample], p [m] (x, y, z in the tracker's frame)."""
    d = np.loadtxt(find_mav0() / "leica0" / "data.csv", delimiter=",", skiprows=1)
    t, p = (d[:, 0] - d[0, 0]) * 1e-9, d[:, 1:4]
    if window is not None:
        m = (t >= window[0]) & (t <= window[1])
        t, p = t[m], p[m]
    return t, p


def rw_kernel(ta, tb, p0, q):
    """Random walk x_dot = w: P_check(t, t') = P_check_0 + Q min(t, t')."""
    ta, tb = np.atleast_1d(np.asarray(ta, float)), np.atleast_1d(np.asarray(tb, float))
    return p0 + q * np.minimum(ta[:, None], tb[None, :])


def gp_regress(Ptt, Pqt, Pqq, C, Rm, y, xt, xq):
    """Barfoot (3.149): mean and covariance at the query times, and the gain."""
    G = Pqt @ C.T @ np.linalg.inv(C @ Ptt @ C.T + Rm)
    return xq + G @ (y - C @ xt), Pqq - G @ C @ Pqt.T, G


def expm(M, terms=40):
    """Matrix exponential by its series (fine for the small matrices here)."""
    M = np.atleast_2d(np.asarray(M, float))
    out, term = np.eye(len(M)), np.eye(len(M))
    for k in range(1, terms):
        term = term @ M / k
        out = out + term
    return out


def Qk_numeric(A, L, Qc, dt, n=2000):
    """(3.212): int_0^dt exp(A(dt - s)) L Qc L^T exp(A(dt - s))^T ds, midpoint rule."""
    A, L, Qc = np.atleast_2d(A).astype(float), np.atleast_2d(L).astype(float), np.atleast_2d(Qc).astype(float)
    out = np.zeros_like(A)
    for s in (np.arange(n) + 0.5) * dt / n:
        E = expm(A * (dt - s), 25)
        out += E @ L @ Qc @ L.T @ E.T
    return out * dt / n


def lifted(times, Phi, Qk, P0):
    """Lifted A (3.169), block-diagonal Q (3.183) and A^-1 (3.185) for times t_0..t_K. Phi(dt), Qk(dt) callables."""
    P0 = np.atleast_2d(P0); K1, n = len(times), len(P0)
    A = np.zeros((K1 * n, K1 * n)); Ainv = np.eye(K1 * n); Q = np.zeros((K1 * n, K1 * n))
    Q[:n, :n] = P0
    for i in range(K1):
        for j in range(i + 1):
            A[i * n:(i + 1) * n, j * n:(j + 1) * n] = Phi(times[i] - times[j])
        if i:
            dt = times[i] - times[i - 1]
            Ainv[i * n:(i + 1) * n, (i - 1) * n:i * n] = -Phi(dt)
            Q[i * n:(i + 1) * n, i * n:(i + 1) * n] = Qk(dt)
    return A, Q, Ainv


def cv_Phi(dt):
    """Constant-velocity model, state (position, velocity): (3.224)."""
    return np.array([[1.0, dt], [0.0, 1.0]])


def cv_Qk(dt, qc=1.0):
    """Constant-velocity model: (3.225)."""
    return qc * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])


def cv_Qk_inv(dt, qc=1.0):
    """(3.226)."""
    return np.array([[12 / dt ** 3, -6 / dt ** 2], [-6 / dt ** 2, 4 / dt]]) / qc


def nonzero_blocks(M, n, tol=1e-9):
    """How many n x n blocks of M have an entry larger than tol times the largest entry of M."""
    K, s = len(M) // n, np.abs(M).max()
    return int(sum(np.abs(M[i * n:(i + 1) * n, j * n:(j + 1) * n]).max() > tol * s for i in range(K) for j in range(K)))

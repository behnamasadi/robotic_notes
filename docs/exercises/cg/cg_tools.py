"""Helpers for the camera-geometry exercise notebooks. numpy only.

The calibration is EuRoC's (Burri et al., IJRR 2016): MH_01_easy, mav0/cam0/sensor.yaml and cam1/sensor.yaml.
The real features and poses come from ../data/cg_euroc_1300.npz (see ../data/make_cg_euroc_1300.py).
Conventions: a camera pose is world -> camera, X_c = R X_w + t; pixels follow OpenCV (the centre of the
first pixel is at 0); distortion coefficients are in OpenCV's order k1, k2, p1, p2.
"""
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------- EuRoC calibration (sensor.yaml)
CAM0 = dict(fx=458.654, fy=457.296, cx=367.215, cy=248.375, D=np.array([-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05]), size=(752, 480))
CAM1 = dict(fx=457.587, fy=456.134, cx=379.999, cy=255.238, D=np.array([-0.28368365, 0.07451284, -0.00010473, -3.55590700e-05]), size=(752, 480))
# the pose of cam1 in cam0 (maps cam1 coordinates into cam0); the baseline is 0.110 m along cam0's x
T_CAM0_CAM1 = np.array([[0.999997256477797, -0.002317135723275, -0.000343393120620, 0.110074137800478],
                        [0.002312067192432, 0.999898048507103, -0.014090668452683, -0.000156612054392],
                        [0.000376008102320, 0.014089835846691, 0.999900662638081, 0.000889382785432],
                        [0, 0, 0, 1.0]])


def K_of(fx, fy, cx, cy, s=0.0):
    return np.array([[fx, s, cx], [0, fy, cy], [0, 0, 1.0]])


K0 = K_of(CAM0["fx"], CAM0["fy"], CAM0["cx"], CAM0["cy"])
K1 = K_of(CAM1["fx"], CAM1["fy"], CAM1["cx"], CAM1["cy"])


# ---------------------------------------------------------------- rotations
def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], float)


def exp_so3(w):
    """The rotation matrix of a rotation vector (Rodrigues)."""
    w = np.asarray(w, float)
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = skew(w / th)
    return np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * k @ k


def rot_err_deg(Ra, Rb):
    """The angle of the rotation between two rotation matrices [deg]."""
    R = Ra.T @ Rb
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return np.degrees(np.arctan2(np.linalg.norm(v), (np.trace(R) - 1) / 2))


def ang_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1)))


def look_at(C, target, up=(0, 0, 1)):
    """World -> camera R, t of an OpenCV camera at C looking at target (z forward, y down)."""
    C, target, up = (np.asarray(a, float) for a in (C, target, up))
    z = target - C
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-9:
        x = np.cross(z, [0, 1, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.vstack([x, y, z])
    return R, -R @ C


def relative(T_W1, T_W2):
    """(R, t) with X2 = R X1 + t, from two camera-to-world poses."""
    T = np.linalg.inv(T_W2) @ T_W1
    return T[:3, :3], T[:3, 3]


# ---------------------------------------------------------------- the pinhole
def project(K, R, t, X):
    """Pixels (N, 2) and depths (N,) of world points X (N, 3). No distortion."""
    Xc = np.atleast_2d(np.asarray(X, float)) @ R.T + t
    x = Xc[:, :2] / Xc[:, 2:3]
    return x @ K[:2, :2].T + K[:2, 2], Xc[:, 2]


def pix_to_norm(K, uv):
    uv = np.atleast_2d(uv)
    h = np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(K).T
    return h[:, :2] / h[:, 2:3]


def norm_to_pix(K, xn):
    xn = np.atleast_2d(xn)
    return xn @ K[:2, :2].T + K[:2, 2]


def hom(x):
    x = np.atleast_2d(x)
    return np.c_[x, np.ones(len(x))]


def P_of(K, R, t):
    return K @ np.c_[R, t]


# ---------------------------------------------------------------- radial-tangential distortion
def distort_radtan(xn, D):
    """OpenCV's forward model on normalised points: where the lens puts an undistorted point."""
    k1, k2, p1, p2 = D[:4]
    x, y = np.atleast_2d(xn).T
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 ** 2
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.c_[xd, yd]


def undistort_radtan_fixed(xd, D, iters=5):
    """The fixed-point inverse (what cv::undistortPoints does by default: 5 rounds)."""
    xd = np.atleast_2d(xd)
    k1, k2, p1, p2 = D[:4]
    x = xd.copy()
    for _ in range(iters):
        X, Y = x.T
        r2 = X * X + Y * Y
        rad = 1 + k1 * r2 + k2 * r2 ** 2
        dx = 2 * p1 * X * Y + p2 * (r2 + 2 * X * X)
        dy = p1 * (r2 + 2 * Y * Y) + 2 * p2 * X * Y
        x = np.c_[(xd[:, 0] - dx) / rad, (xd[:, 1] - dy) / rad]
    return x


def undistort_radtan_newton(xd, D, iters=20):
    """The inverse by Newton's method on distort(x) - xd = 0 (numerical 2x2 Jacobian)."""
    xd = np.atleast_2d(xd)
    x = xd.copy()
    h = 1e-7
    for _ in range(iters):
        f = distort_radtan(x, D) - xd
        J = np.zeros((len(x), 2, 2))
        for j in range(2):
            e = np.zeros(2)
            e[j] = h
            J[:, :, j] = (distort_radtan(x + e, D) - distort_radtan(x - e, D)) / (2 * h)
        x = x - np.linalg.solve(J, f[:, :, None])[:, :, 0]
    return x


def undistorted_pixels(K, D, uv):
    """Raw pixels -> undistorted normalised points, and undistorted pixels with the same K."""
    xn = undistort_radtan_newton(pix_to_norm(K, uv), D)
    return xn, norm_to_pix(K, xn)


# ---------------------------------------------------------------- two views
def epiline_dist(F, x1, x2):
    """Distance of each x2 to its epipolar line F x1, in x2's units."""
    l2 = hom(x1) @ F.T
    return np.abs(np.sum(hom(x2) * l2, 1)) / np.hypot(l2[:, 0], l2[:, 1])


def null_vector(A):
    """The unit vector that A sends closest to zero (last right singular vector), and the singular values."""
    _, s, Vt = np.linalg.svd(A)
    return Vt[-1], s


def triangulate_dlt(P1, P2, x1, x2):
    """The DLT: for each pair of image points, the null vector of the 4x4 matrix of the two cameras."""
    out = []
    for a, b in zip(np.atleast_2d(x1), np.atleast_2d(x2)):
        A = np.array([a[0] * P1[2] - P1[0], a[1] * P1[2] - P1[1], b[0] * P2[2] - P2[0], b[1] * P2[2] - P2[1]])
        X, _ = null_vector(A)
        out.append(X[:3] / X[3])
    return np.array(out)


def triangulate_midpoint(C1, d1, C2, d2):
    """Midpoint of the shortest segment between the rays C1 + a d1 and C2 + b d2."""
    A = np.array([[d1 @ d1, -d1 @ d2], [d1 @ d2, -d2 @ d2]])
    rhs = np.array([d1 @ (C2 - C1), d2 @ (C2 - C1)])
    a, b = np.linalg.solve(A, rhs)
    return (C1 + a * d1 + C2 + b * d2) / 2


def triangulate_opt(Ps, xs, X0, iters=15):
    """Gauss-Newton on the reprojection error of one point over any number of views."""
    X = np.array(X0, float)
    for _ in range(iters):
        r, J = [], []
        for P, x in zip(Ps, xs):
            h = P @ np.r_[X, 1]
            r.append(h[:2] / h[2] - x)
            J.append((P[:2, :3] * h[2] - np.outer(h[:2], P[2, :3])) / h[2] ** 2)
        r, J = np.concatenate(r), np.vstack(J)
        X = X - np.linalg.lstsq(J, r, rcond=None)[0]
    return X


# ---------------------------------------------------------------- the real data
def euroc():
    """The arrays of ../data/cg_euroc_1300.npz as a dict (real EuRoC MH_01 features, matches and poses)."""
    for p in [Path.cwd(), *Path.cwd().parents]:
        f = p / "data" / "cg_euroc_1300.npz"
        if f.exists():
            return dict(np.load(f))
    raise FileNotFoundError("data/cg_euroc_1300.npz not found above " + str(Path.cwd()))


def euroc_stereo_points(epi_px=1.0, zmin=0.3, zmax=30.0):
    """The points triangulated (DLT, then Gauss-Newton on both images) from the cam0/cam1 matches at image 1300.
    Kept: within epi_px of the epipolar line and between zmin and zmax in front of both cameras.
    Returns a dict: X (N, 3) in cam0's frame, kp0 (index of each point's feature in kp0_1300), x0, x1 (undistorted
    normalised points), p0, p1 (undistorted pixels), R01, t01 (cam0 -> cam1), n_matches."""
    M = euroc()
    s = M["s_1300"]
    x0, p0 = undistorted_pixels(K0, CAM0["D"], M["kp0_1300"][s[:, 0]])
    x1, p1 = undistorted_pixels(K1, CAM1["D"], M["kp1_1300"][s[:, 1]])
    T10 = np.linalg.inv(T_CAM0_CAM1)
    R, t = T10[:3, :3], T10[:3, 3]
    E = skew(t) @ R
    l = hom(x0) @ E.T
    epi = np.abs(np.sum(hom(x1) * l, 1)) / np.hypot(l[:, 0], l[:, 1]) * K1[0, 0]
    P0, P1 = np.c_[np.eye(3), np.zeros(3)], np.c_[R, t]
    X = triangulate_dlt(P0, P1, x0, x1)
    X = np.array([triangulate_opt([P0, P1], [a, b], Xi, iters=5) for a, b, Xi in zip(x0, x1, X)])
    keep = (epi < epi_px) & (X[:, 2] > zmin) & (X[:, 2] < zmax) & ((X @ R.T + t)[:, 2] > zmin)
    return dict(X=X[keep], kp0=s[keep, 0], p0=p0[keep], p1=p1[keep], x0=x0[keep], x1=x1[keep], n_matches=len(s), R01=R, t01=t)


def euroc_seen_at_1310(st):
    """Which of the stereo points st["X"] were matched in cam0 at image 1310: (indices into st["X"], raw pixels there)."""
    M = euroc()
    pos = {int(k): i for i, k in enumerate(st["kp0"])}
    pi, uv = [], []
    for a, b in M["m_1300_1310"]:
        if int(a) in pos:
            pi.append(pos[int(a)])
            uv.append(M["kp0_1310"][b])
    return np.array(pi, int), np.array(uv)


def video(name, got, said, tol):
    """Print a computed number beside the one the video says, and whether they agree at the video's precision."""
    got, said = np.asarray(got, float), np.asarray(said, float)
    ok = bool(np.all(np.abs(got - said) <= tol))
    txt = np.array2string(got, formatter={"float_kind": lambda x: f"{x:.4g}"}) if got.ndim else f"{float(got):.4g}"
    print(f"  {'ok ' if ok else 'MISMATCH'} {name}: computed {txt}, video says {said.tolist()}")
    return ok

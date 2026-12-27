"""Helpers shared by the exercise notebooks of the Reconstruction series (docs/exercises/rc).

Frames: the camera frame has x to the right, y down and z forward along the optical axis, so a point's
third coordinate is its depth Z. numpy only.
"""
from pathlib import Path

import numpy as np


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0.0]])


def rodrigues(w):
    """Rotation matrix of the rotation vector w [rad]."""
    w = np.asarray(w, float)
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    K = skew(w / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def angle_deg(u, v):
    """Angle between two vectors, in degrees."""
    return float(np.degrees(np.arccos(np.clip(unit(u) @ unit(v), -1, 1))))


def Kmat(f, c):
    """Calibration matrix of a pinhole camera: focal length f [px], image centre c = (cx, cy) [px]."""
    return np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1.0]])


def pixel(K, Xc):
    """Pinhole projection of camera-frame point(s): K X, then divide by the third number."""
    h = np.atleast_2d(Xc) @ K.T
    return h[:, :2] / h[:, 2:]


def meet(C1, d1, C2, d2):
    """The point nearest to two rays (centre, direction): where they meet when they do meet."""
    A, b = np.zeros((3, 3)), np.zeros(3)
    for C, d in ((C1, unit(d1)), (C2, unit(d2))):
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ np.asarray(C, float)
    return np.linalg.solve(A, b)


def two_photo_angle(Xp, b):
    """Angle between the rays from two camera centres (0 and b) to the point Xp.

    Returns dict(d, b_par, b_perp, exact, tan_formula, ratio): distance from the first centre, the parts of the
    baseline along and across the line of sight, the exact angle [deg], atan(b_perp / (d - b_par)) [deg] and
    the small-baseline ratio b_perp / d [deg].
    """
    Xp, b = np.asarray(Xp, float), np.asarray(b, float)
    d = float(np.linalg.norm(Xp))
    b_par = float(b @ unit(Xp))
    b_perp = float(np.linalg.norm(b - b_par * unit(Xp)))
    return dict(d=d, b_par=b_par, b_perp=b_perp, exact=angle_deg(Xp, Xp - b),
                tan_formula=float(np.degrees(np.arctan2(b_perp, d - b_par))), ratio=float(np.degrees(b_perp / d)))


# ---------------------------------------------------------------- a small simulated bundle adjustment (notebook 08)
def proj(f, R, t, X, c=(0.0, 0.0)):
    """Pinhole: world point(s) X to pixels, with the camera frame x = R X + t."""
    Xc = np.atleast_2d(X) @ np.asarray(R).T + t
    return np.c_[f * Xc[:, 0] / Xc[:, 2] + c[0], f * Xc[:, 1] / Xc[:, 2] + c[1]]


def Rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ba_setup(n_cam=5, n_pt=24, parallel=False, tilt_deg=0.0, seed=3):
    """A simulated scene: n_pt points in a slab and n_cam cameras about 8 to 10 m away.
    parallel=False: the cameras stand on an arc and each is turned towards the origin.
    parallel=True: all cameras look the same way (tilt_deg tilts the last one).
    Returns the points (n_pt, 3) and the cameras as lists of R and t (x_cam = R X + t)."""
    r = np.random.default_rng(seed)
    Xw = np.c_[r.uniform(-4, 4, n_pt), r.uniform(-3, 3, n_pt), r.uniform(-1.0, 1.0, n_pt)]
    Rs, ts = [], []
    for i in range(n_cam):
        C = np.array([r.uniform(-3, 3), r.uniform(-2, 2), -10.0 + (r.uniform(-1.5, 1.5) if parallel else 0)])
        if parallel:
            R = np.eye(3)
            if tilt_deg and i == n_cam - 1:
                R = Rx(np.radians(tilt_deg)).T
        else:
            C = np.array([8 * np.sin(0.5 * i - 1), r.uniform(-2, 2), -8 * np.cos(0.5 * i - 1)])
            z = unit(-C); x = unit(np.cross([0, 1, 0.0], z)); y = np.cross(z, x)
            R = np.stack([x, y, z])
        Rs.append(R); ts.append(-R @ C)
    return Xw, Rs, ts


def ba_jacobian(Xw, Rs, ts, f=1000.0, free_f=False, fixed_cams=()):
    """Jacobian of all the pixels with respect to the camera poses (6 numbers each: a small turn, a small shift),
    the points (3 each) and, with free_f, one focal length shared by all cameras; by central differences.
    Columns: the cameras that are not fixed, then the points, then the focal length."""
    m, n = len(Rs), len(Xw)

    def pixels(dc, dp, df):
        return np.concatenate([proj(f + df, Rs[i] @ rodrigues(dc[i, :3]), ts[i] + dc[i, 3:], Xw + dp).ravel() for i in range(m)])

    cols, eps = [], 1e-6
    z_c, z_p = np.zeros((m, 6)), np.zeros((n, 3))
    for i in range(m):
        if i in fixed_cams:
            continue
        for k in range(6):
            e = z_c.copy(); e[i, k] = eps
            cols.append((pixels(e, z_p, 0) - pixels(-e, z_p, 0)) / (2 * eps))
    for j in range(n):
        for k in range(3):
            e = z_p.copy(); e[j, k] = eps
            cols.append((pixels(z_c, e, 0) - pixels(z_c, -e, 0)) / (2 * eps))
    if free_f:
        cols.append((pixels(z_c, z_p, eps) - pixels(z_c, z_p, -eps)) / (2 * eps))
    return np.array(cols).T


def nullity(J, rel=1e-6):
    """How many singular values of J are zero (below rel times the largest), the gap above them, and all of them."""
    s = np.linalg.svd(J, compute_uv=False)
    k = int((s < rel * s[0]).sum())
    gap = s[len(s) - k - 1] / max(s[len(s) - k], 1e-300) if k else np.inf
    return k, gap, s


def umeyama(A, B):
    """Similarity (s, R, t) with B ~ s R A + t, least squares (Umeyama 1991)."""
    ma, mb = A.mean(0), B.mean(0)
    A0, B0 = A - ma, B - mb
    U, S, Vt = np.linalg.svd(B0.T @ A0 / len(A))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / (A0 ** 2).sum() * len(A)
    return s, R, mb - s * R @ ma


def pieces(nodes, linked):
    """Sizes of the connected pieces of a graph, largest first. linked(a, b) says whether two nodes are joined."""
    nodes = list(nodes)
    par = {i: i for i in nodes}

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x

    for i, a in enumerate(nodes):
        for b in nodes[i + 1:]:
            if linked(a, b):
                par[find(a)] = find(b)
    sizes = {}
    for i in nodes:
        sizes[find(i)] = sizes.get(find(i), 0) + 1
    return sorted(sizes.values(), reverse=True)


# ---------------------------------------------------------------- EuRoC MH_01 and its cam0 (notebook 17)
# cam0/sensor.yaml of EuRoC MH_01: fu, fv, cu, cv; resolution; rate
FX, FY, CX, CY = 458.654, 457.296, 367.215, 248.375
W, H = 752, 480
CAM_HZ = 20
# T_BS of cam0: camera frame -> body (IMU) frame, as stored in the dataset
T_BS_RAW = np.array([[0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
                     [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
                     [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
                     [0.0, 0.0, 0.0, 1.0]])
T0_NS = 1403636579758555392          # stamp of the first IMU sample of MH_01 [ns]


def q2R(q):
    """Rotation matrix of a unit quaternion (w, x, y, z)."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_angle(R):
    """Angle of a rotation matrix, in degrees."""
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def T_BC():
    """The camera-to-body extrinsic with its rotation block made exactly orthogonal."""
    T = T_BS_RAW.copy()
    U, _, Vt = np.linalg.svd(T[:3, :3])
    T[:3, :3] = U @ Vt
    return T


def euroc_dir():
    """data/euroc/MH_01_easy/mav0 of this repository, found by walking up from the notebook's directory."""
    for q in [Path.cwd(), *Path.cwd().parents]:
        d = q / "data" / "euroc" / "MH_01_easy" / "mav0"
        if (d / "state_groundtruth_estimate0" / "data.csv").exists():
            return d
    raise FileNotFoundError("data/euroc/MH_01_easy/mav0 not found above " + str(Path.cwd()))


def euroc_frames(step=10):
    """EuRoC MH_01: camera poses at 20 Hz from the 200 Hz ground truth (every `step`-th sample), and the gyro log.

    Returns a dict: t (s from the first ground-truth sample), t_abs (s from the first IMU sample), R_WB, p_WB
    (body = IMU), R_WC, p_WC of cam0 (a point x in the camera frame is R_WC x + p_WC in the world), BG (the
    ground truth's gyro bias), path_m (length of the 200 Hz path), and gyro_t, gyro_w (the whole gyro log)."""
    d = euroc_dir()
    gt = np.loadtxt(d / "state_groundtruth_estimate0" / "data.csv", delimiter=",", skiprows=1)
    imu = np.loadtxt(d / "imu0" / "data.csv", delimiter=",", skiprows=1)
    gt_t = (gt[:, 0] - T0_NS) * 1e-9
    P, Q, BG = gt[:, 1:4], gt[:, 4:8], gt[:, 11:14]
    Q = Q / np.linalg.norm(Q, axis=1, keepdims=True)
    idx = np.arange(0, len(Q), step)
    R_WB = np.array([q2R(q) for q in Q[idx]])
    p_WB = P[idx]
    Tbc = T_BC()
    return dict(t=gt_t[idx] - gt_t[0], t_abs=gt_t[idx], R_WB=R_WB, p_WB=p_WB, R_WC=R_WB @ Tbc[:3, :3],
                p_WC=p_WB + R_WB @ Tbc[:3, 3], BG=BG[idx], path_m=float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()),
                gyro_t=(imu[:, 0] - T0_NS) * 1e-9, gyro_w=imu[:, 1:4])


def hall(p_WC, n=6000, seed=20261126, margin=4.0, below=1.0, above=4.0):
    """SIMULATED landmarks: n points spread evenly by area over the six faces of a box around the flight.
    Walls `margin` metres beyond the furthest camera position on each side, the floor `below` metres under
    the lowest, the ceiling `above` metres over the highest. Returns the points and the box's two corners."""
    lo = p_WC.min(0) - np.array([margin, margin, below])
    hi = p_WC.max(0) + np.array([margin, margin, above])
    r = np.random.default_rng(seed)
    d = hi - lo
    areas = np.array([d[1] * d[2], d[1] * d[2], d[0] * d[2], d[0] * d[2], d[0] * d[1], d[0] * d[1]])
    face = r.choice(6, size=n, p=areas / areas.sum())
    X = lo + r.uniform(0, 1, (n, 3)) * d
    for f in range(6):
        ax, side = f // 2, f % 2
        X[face == f, ax] = hi[ax] if side else lo[ax]
    return X, lo, hi


def cam_project(R_WC, p_WC, X):
    """cam0's pinhole projection of world points X (n, 3) from one camera pose: pixels (n, 2) and depths (n,)."""
    Xc = (X - p_WC) @ R_WC
    z = Xc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = np.c_[FX * Xc[:, 0] / z + CX, FY * Xc[:, 1] / z + CY]
    return uv, z


def in_view(R_WC, p_WC, X):
    """Mask of the points in front of the camera and inside the 752 x 480 image; their pixels and depths."""
    uv, z = cam_project(R_WC, p_WC, X)
    ok = (z > 0.1) & (uv[:, 0] >= 0) & (uv[:, 0] <= W) & (uv[:, 1] >= 0) & (uv[:, 1] <= H)
    return ok, uv, z


def video(name, got, said, tol):
    """Print a computed number beside the one the video says, and whether they agree at the video's precision."""
    got, said = np.asarray(got, float), np.asarray(said, float)
    ok = bool(np.all(np.abs(got - said) <= tol))
    txt = np.array2string(got, formatter={"float_kind": lambda x: f"{x:.4g}"}) if got.ndim else f"{float(got):.4g}"
    print(f"  {'ok ' if ok else 'MISMATCH'} {name}: computed {txt}, video says {said.tolist()}")
    return ok

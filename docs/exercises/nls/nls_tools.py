"""Helpers for the nonlinear least squares exercise notebooks. numpy and scipy.

The planar pose-graph functions (wrap ... anchor) are the ones of ../fg/fg_tools.py, copied so that this
directory stands alone. Data: data/slam/input_INTEL_g2o.g2o of this repository (the Intel Research Lab pose graph).
"""
from pathlib import Path

import numpy as np

FILES = {"INTEL": "input_INTEL_g2o.g2o"}


def data_dir():
    """data/slam of this repository, found by walking up from the notebook's directory."""
    for p in [Path.cwd(), *Path.cwd().parents]:
        if (p / "data" / "slam" / FILES["INTEL"]).exists():
            return p / "data" / "slam"
    raise FileNotFoundError("data/slam/input_INTEL_g2o.g2o not found above " + str(Path.cwd()))


def wrap(a):
    """An angle brought into [-pi, pi)."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def rot2(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])


def compose(x, z):
    """The pose reached from pose x by the relative pose z (z is written in x's own frame)."""
    c, s = np.cos(x[2]), np.sin(x[2])
    return np.array([x[0] + c * z[0] - s * z[1], x[1] + s * z[0] + c * z[1], wrap(x[2] + z[2])])


def hfun(xi, xj):
    """The prediction: pose j seen from pose i, R_i^T (p_j - p_i) and theta_j - theta_i."""
    c, s = np.cos(xi[2]), np.sin(xi[2])
    dx, dy = xj[0] - xi[0], xj[1] - xi[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(xj[2] - xi[2])])


def load_g2o(name="INTEL"):
    """(X, E, lines): the file's poses as an n x 3 array, its measurements as a list of
    (i, j, z, Omega) with Omega the 3 x 3 information matrix as typed, and the raw EDGE lines."""
    V, E, lines = {}, [], []
    for line in open(data_dir() / FILES[name]):
        p = line.split()
        if not p:
            continue
        if p[0] == "VERTEX_SE2":
            V[int(p[1])] = np.array(p[2:5], float)
        elif p[0] == "EDGE_SE2":
            a = [float(v) for v in p[3:12]]
            Om = np.array([[a[3], a[4], a[5]], [a[4], a[6], a[7]], [a[5], a[7], a[8]]])
            E.append((int(p[1]), int(p[2]), np.array(a[:3]), Om))
            lines.append(line.strip())
    return np.array([V[i] for i in range(len(V))]), E, lines


def frame_matrix(z):
    """M = blkdiag(R(theta_z)^T, 1). The file's Omega weighs the residual seen from the measured
    pose j, which is M r for our residual r (written in the frame of pose i)."""
    M = np.eye(3)
    M[:2, :2] = rot2(z[2]).T
    return M


def measured_frame(E):
    """The same measurements with Omega turned so that it applies to our residual: M^T Omega M."""
    return [(i, j, z, frame_matrix(z).T @ Om @ frame_matrix(z)) for i, j, z, Om in E]


def oplus(x, d):
    """x (+) d for a pose (or an array of poses) stored as (x, y, theta): add, and wrap the angle."""
    y = np.asarray(x, float) + np.asarray(d, float)
    y[..., 2] = wrap(y[..., 2])
    return y


def anchor(X):
    """Move the whole map rigidly so that pose 0 sits at the origin, facing along x. The cost does not change.
    Two maps are compared only after both have been anchored."""
    a = -X[0, 2]
    Y = X.copy()
    Y[:, :2] = (X[:, :2] - X[0, :2]) @ rot2(a).T
    Y[:, 2] = wrap(X[:, 2] + a)
    return Y


class PoseGraph:
    """A planar pose graph, linearised for all measurements at once. E = [(i, j, z, Omega)], n poses.
    Residual of one measurement: R_i^T (p_j - p_i) and theta_j - theta_i, minus z, the angle wrapped.
    prior: added to the diagonal of pose 0's block (0 for none)."""

    def __init__(self, E, n, prior=0.0):
        self.n, self.prior = n, prior
        self.i = np.array([e[0] for e in E])
        self.j = np.array([e[1] for e in E])
        self.z = np.array([e[2] for e in E])
        self.Om = np.array([e[3] for e in E])
        k = np.arange(3)
        blk = lambda a, b: (3 * a[:, None, None] + k[None, :, None] + 0 * k[None, None, :], 3 * b[:, None, None] + 0 * k[None, :, None] + k[None, None, :])
        idx = [blk(self.i, self.i), blk(self.i, self.j), blk(self.j, self.i), blk(self.j, self.j)]
        self.rows = np.concatenate([r.ravel() for r, _ in idx])
        self.cols = np.concatenate([c.ravel() for _, c in idx])

    def lin(self, X):
        """Residuals (m, 3) and the Jacobian blocks A = dr/dx_i, B = dr/dx_j, each (m, 3, 3)."""
        xi, xj = X[self.i], X[self.j]
        c, s = np.cos(xi[:, 2]), np.sin(xi[:, 2])
        dx, dy = xj[:, 0] - xi[:, 0], xj[:, 1] - xi[:, 1]
        r = np.stack([c * dx + s * dy - self.z[:, 0], -s * dx + c * dy - self.z[:, 1], wrap(xj[:, 2] - xi[:, 2] - self.z[:, 2])], axis=1)
        o, l = np.zeros_like(c), np.ones_like(c)
        A = np.stack([np.stack([-c, -s, -s * dx + c * dy], 1), np.stack([s, -c, -c * dx - s * dy], 1), np.stack([o, o, -l], 1)], 1)
        B = np.stack([np.stack([c, s, o], 1), np.stack([-s, c, o], 1), np.stack([o, o, l], 1)], 1)
        return r, A, B

    def chi2(self, X):
        """The cost: the sum of r^T Omega r."""
        r, _, _ = self.lin(X)
        return float(np.einsum("ni,nij,nj->", r, self.Om, r))

    def system(self, X):
        """Lambda = sum J^T Omega J (scipy sparse), eta = -sum J^T Omega r, and the cost, at the poses X."""
        from scipy.sparse import coo_matrix, diags
        r, A, B = self.lin(X)
        AO = np.einsum("nki,nkl->nil", A, self.Om)
        BO = np.einsum("nki,nkl->nil", B, self.Om)
        vals = np.concatenate([(AO @ A).ravel(), (AO @ B).ravel(), (BO @ A).ravel(), (BO @ B).ravel()])
        L = coo_matrix((vals, (self.rows, self.cols)), shape=(3 * self.n, 3 * self.n)).tocsc()
        add = np.zeros(3 * self.n)
        add[:3] = self.prior
        L = (L + diags(add)).tocsc()
        eta = np.zeros((self.n, 3))
        np.add.at(eta, self.i, -np.einsum("nil,nl->ni", AO, r))
        np.add.at(eta, self.j, -np.einsum("nil,nl->ni", BO, r))
        return L, eta.ravel(), float(np.einsum("ni,nij,nj->", r, self.Om, r))


def solve_intel():
    """The Intel file solved by Gauss-Newton from the poses stored in it, pose 0 pinned by a prior of 1e6.
    Returns (X, E, cost history); E has Omega turned to our residual (measured_frame)."""
    from scipy.sparse.linalg import splu
    X, E_file, _ = load_g2o("INTEL")
    E = measured_frame(E_file)
    G = PoseGraph(E, len(X), prior=1e6)
    hist = [G.chi2(X)]
    for _ in range(60):
        L, eta, _ = G.system(X)
        d = splu(L, permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options=dict(SymmetricMode=True)).solve(eta)
        X = oplus(X, d.reshape(-1, 3))
        hist.append(G.chi2(X))
        if np.linalg.norm(d) < 1e-6:
            break
    return X, E, hist


class LoopWeightProblem:
    """The video's pose graph for learning one weight. Half real, half SIMULATED:
    the layout is real (the first N poses of the solved Intel map are the truth, and the measurements join the same
    pairs of poses as in the file); the measurements themselves are simulated from that truth with Gaussian noise,
    sig_o for odometry and loop_factor times as much for loop closures. The solver is given the odometry's
    information for both kinds, and multiplies the loop closures' by exp(theta).

      inner cost   F(x, theta) = (odometry cost) + exp(theta) * (loop-closure cost),  pose 0 held
      outer loss   L(x) = 1/2 * sum over the poses of |position - true position|^2

    The unknowns are the poses 1 .. N-1, three numbers each: vectors of length 3 (N - 1)."""

    def __init__(self, X_solved, E, N=300, sig_o=(0.05, 0.05, np.radians(1.0)), loop_factor=4.0, seed=20261129):
        self.T = anchor(X_solved[:N])
        rng = np.random.default_rng(seed)
        pairs = [(i, j) for i, j, _, _ in E if i < N and j < N]
        so = np.array(sig_o)
        sl = so * loop_factor
        self.E_o, self.E_l = [], []
        for i, j in pairs:
            is_loop = abs(i - j) > 1
            z = hfun(self.T[i], self.T[j]) + rng.normal(0, sl if is_loop else so)
            z[2] = wrap(z[2])
            (self.E_l if is_loop else self.E_o).append((i, j, z, np.diag(1 / so ** 2)))
        self.N = N
        self.theta_true = float(np.log(1 / loop_factor ** 2))
        X0 = np.zeros((N, 3))
        X0[0] = self.T[0]
        odo = {(i, j): z for i, j, z, _ in self.E_o}
        for k in range(N - 1):
            X0[k + 1] = compose(X0[k], odo[(k, k + 1)])
        self.X0 = X0                                   # the start of every inner solve: the odometry chained
        self.Go, self.Gl = PoseGraph(self.E_o, N), PoseGraph(self.E_l, N)

    def parts(self, X):
        """(Lambda_o, eta_o, Lambda_l, eta_l) of the odometry and of the loop closures, pose 0's rows and columns removed."""
        Lo, eo, _ = self.Go.system(X)
        Ll, el, _ = self.Gl.system(X)
        return Lo.toarray()[3:, 3:], eo[3:], Ll.toarray()[3:, 3:], el[3:]

    def free_parts(self, X):
        """Lambda_o and Lambda_l with pose 0 left in (nothing held)."""
        return self.Go.system(X)[0].toarray(), self.Gl.system(X)[0].toarray()

    def F(self, X, th):
        """The inner cost."""
        return self.Go.chi2(X) + np.exp(th) * self.Gl.chi2(X)

    def grad(self, X, th):
        """The gradient of the inner cost with respect to the unknowns: -2 (eta_o + exp(theta) eta_l)."""
        return -2 * (self.Go.system(X)[1][3:] + np.exp(th) * self.Gl.system(X)[1][3:])

    def plus(self, X, d):
        """The poses after the step d (pose 0 is not moved)."""
        Y = X.copy()
        Y[1:] = oplus(X[1:], d.reshape(-1, 3))
        return Y

    def gn(self, th, K=None, tol=1e-11):
        """The inner solve by Gauss-Newton from X0. K = None: until the step is below tol, returns (X, steps taken).
        K = a number: exactly K steps."""
        X = self.X0.copy()
        for k in range(K if K is not None else 100):
            Lo, eo, Ll, el = self.parts(X)
            d = np.linalg.solve(Lo + np.exp(th) * Ll, eo + np.exp(th) * el)
            X = self.plus(X, d)
            if K is None and np.linalg.norm(d) < tol:
                return X, k + 1
        return X, K

    def gd(self, th, K, step):
        """K steps of plain gradient descent on the inner cost from X0."""
        X = self.X0.copy()
        for _ in range(K):
            X = self.plus(X, -step * self.grad(X, th))
        return X

    def outer(self, X):
        """The outer loss."""
        return 0.5 * float(np.sum((X[:, :2] - self.T[:, :2]) ** 2))

    def dL_dx(self, X):
        """The derivative of the outer loss with respect to the unknowns."""
        g = np.zeros((self.N, 3))
        g[:, :2] = X[:, :2] - self.T[:, :2]
        return g[1:].ravel()

    def hess_exact(self, X, th, h=1e-6):
        """The exact Hessian of the inner cost, by central differences of its gradient (one column per unknown)."""
        n = 3 * (self.N - 1)
        H = np.zeros((n, n))
        for k in range(n):
            e = np.zeros(n)
            e[k] = h
            H[:, k] = (self.grad(self.plus(X, e), th) - self.grad(self.plus(X, -e), th)) / (2 * h)
        return (H + H.T) / 2



def video(name, got, said, tol):
    """Print a computed number beside the one the video says, and whether they agree at the video's precision."""
    got, said = np.asarray(got, float), np.asarray(said, float)
    ok = bool(np.all(np.abs(got - said) <= tol))
    txt = np.array2string(got, formatter={"float_kind": lambda x: f"{x:.4g}"}) if got.ndim else f"{float(got):.4g}"
    print(f"  {'ok ' if ok else 'MISMATCH'} {name}: computed {txt}, video says {said.tolist()}")
    return ok

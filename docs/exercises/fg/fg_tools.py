"""Helpers shared by the factor-graph exercises (series "Factor Graphs for SLAM").

A planar pose is stored as three numbers (x, y, theta) in the world frame. Everything here is the
same few lines the videos use; the exercises ask you to write most of them yourself first.

Data: the pose-graph benchmark files in data/slam of this repository (g2o text format).
"""
from pathlib import Path

import numpy as np

FILES = {"INTEL": "input_INTEL_g2o.g2o", "MITb": "input_MITb_g2o.g2o", "M3500": "input_M3500_g2o.g2o"}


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


def res(xi, xj, z):
    """The residual: prediction minus measurement, with the angle wrapped."""
    r = hfun(xi, xj) - z
    r[2] = wrap(r[2])
    return r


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


def chain_odometry(E, n):
    """Every pose from pose 0 = (0, 0, 0), by composing the odometry measurements (j = i + 1) in order."""
    odo = {i: z for i, j, z, _ in E if j == i + 1}
    X = np.zeros((n, 3))
    for k in range(n - 1):
        X[k + 1] = compose(X[k], odo[k])
    return X


def chi2(X, E):
    """The cost: the sum over all measurements of r^T Omega r."""
    return float(sum(res(X[i], X[j], z) @ Om @ res(X[i], X[j], z) for i, j, z, Om in E))


def oplus(x, d):
    """x (+) d for a pose (or an array of poses) stored as (x, y, theta): add, and wrap the angle."""
    y = np.asarray(x, float) + np.asarray(d, float)
    y[..., 2] = wrap(y[..., 2])
    return y


def jac(xi, xj):
    """A = dr/dx_i and B = dr/dx_j of the residual of a measurement between two poses."""
    c, s = np.cos(xi[2]), np.sin(xi[2])
    dx, dy = xj[0] - xi[0], xj[1] - xi[1]
    A = np.array([[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy], [0, 0, -1.0]])
    B = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])
    return A, B


def assemble_dense(X, E, prior=1e6):
    """Lambda = sum of J^T Omega J and eta = -sum of J^T Omega r, four blocks per measurement.
    prior: a weight on pose 0 (prior * I added to its block) that pins it; 0 for none."""
    n = len(X)
    L, eta = np.zeros((3 * n, 3 * n)), np.zeros(3 * n)
    for i, j, z, Om in E:
        A, B = jac(X[i], X[j])
        r = res(X[i], X[j], z)
        si, sj = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
        L[si, si] += A.T @ Om @ A
        L[si, sj] += A.T @ Om @ B
        L[sj, si] += B.T @ Om @ A
        L[sj, sj] += B.T @ Om @ B
        eta[si] -= A.T @ Om @ r
        eta[sj] -= B.T @ Om @ r
    if prior:
        L[:3, :3] += prior * np.eye(3)
    return L, eta


def anchor(X):
    """Move the whole map rigidly so that pose 0 sits at the origin, facing along x. The cost does not change.
    Two maps are compared only after both have been anchored."""
    a = -X[0, 2]
    Y = X.copy()
    Y[:, :2] = (X[:, :2] - X[0, :2]) @ rot2(a).T
    Y[:, 2] = wrap(X[:, 2] + a)
    return Y


def map_rms(X, ref):
    """Root-mean-square distance between the positions of two maps [m], and between their headings [deg], both anchored."""
    A, B = anchor(X), anchor(ref)
    d = np.linalg.norm(A[:, :2] - B[:, :2], axis=1)
    return float(np.sqrt(np.mean(d ** 2))), float(np.degrees(np.sqrt(np.mean(wrap(A[:, 2] - B[:, 2]) ** 2))))


def assemble_sparse(X, E, prior=1e6, damp=0.0):
    """assemble_dense for a large map: Lambda as a scipy sparse matrix, and eta.
    damp: Levenberg-Marquardt's lambda; adds damp * diag(Lambda) to the diagonal."""
    import scipy.sparse as sp
    n = len(X)
    rows, cols, vals = [], [], []
    eta = np.zeros(3 * n)
    k3 = np.arange(3)
    for i, j, z, Om in E:
        A, B = jac(X[i], X[j])
        r = res(X[i], X[j], z)
        AO, BO = A.T @ Om, B.T @ Om
        for a, b, M in ((i, i, AO @ A), (i, j, AO @ B), (j, i, BO @ A), (j, j, BO @ B)):
            rows.append(np.repeat(3 * a + k3, 3)); cols.append(np.tile(3 * b + k3, 3)); vals.append(M.ravel())
        eta[3 * i:3 * i + 3] -= AO @ r
        eta[3 * j:3 * j + 3] -= BO @ r
    rows.append(k3); cols.append(k3); vals.append(np.full(3, float(prior)))
    L = sp.coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n, 3 * n)).tocsc()
    if damp > 0:
        L = L + damp * sp.diags(L.diagonal())
    return L, eta


def solve_sparse(L, eta):
    """Solve Lambda delta = eta by a sparse Cholesky-like factorisation (SuperLU, symmetric mode)."""
    from scipy.sparse.linalg import splu
    return splu(L.tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options=dict(SymmetricMode=True)).solve(eta)


def video(name, got, said, tol):
    """Print a computed number beside the one the video says, and whether they agree at the video's precision."""
    got, said = np.asarray(got, float), np.asarray(said, float)
    ok = bool(np.all(np.abs(got - said) <= tol))
    txt = np.array2string(got, formatter={"float_kind": lambda x: f"{x:.4g}"}) if got.ndim else f"{float(got):.4g}"
    print(f"  {'ok ' if ok else 'MISMATCH'} {name}: computed {txt}, video says {said.tolist()}")
    return ok


# ---------------------------------------------------------------- Victoria Park: poses and landmarks (video 5)
VP_SIG_ODO = np.sqrt([1e-4, 4e-6, 4e-6])     # the file's odometry covariance, as standard deviations [m, m, rad]
VP_VAR_SIGHT = 0.4                           # the file's sighting covariance, 0.4 I [m^2]


def load_victoria_park():
    """data/slam/victoria_park.txt (the file GTSAM ships): ODOMETRY i j dx dy dtheta + covariance, and
    LANDMARK i l x y + covariance, where (x, y) is the landmark seen from pose i: ahead, to the left.
    Poses and landmarks share one id space in the file; they are renumbered from 0 here.
    Returns a dict: NP, NL, VO = [(i, j, z)], VL = [(pose, landmark, z)], pids, lids (the file's ids),
    odo_cov, lm_cov (the distinct covariances in the file), first_sighting (as in the file)."""
    vo, vl = [], []
    for line in open(data_dir() / "victoria_park.txt"):
        p = line.split()
        if p[0] == "ODOMETRY":
            vo.append((int(p[1]), int(p[2]), np.array(p[3:6], float), tuple(float(v) for v in p[6:12])))
        elif p[0] == "LANDMARK":
            vl.append((int(p[1]), int(p[2]), np.array(p[3:5], float), tuple(float(v) for v in p[5:8])))
    pids = sorted({i for i, _, _, _ in vo} | {j for _, j, _, _ in vo})
    lids = sorted({j for _, j, _, _ in vl})
    pid = {v: k for k, v in enumerate(pids)}
    lix = {v: k for k, v in enumerate(lids)}
    return dict(NP=len(pids), NL=len(lids), VO=[(pid[i], pid[j], z) for i, j, z, _ in vo], VL=[(pid[i], lix[j], z) for i, j, z, _ in vl],
                pids=pids, lids=lids, odo_cov=sorted({c for *_, c in vo}), lm_cov=sorted({c for *_, c in vl}), first_sighting=vl[0][:3])


def res_lm(x, l, z):
    """Residual of a sighting: the landmark l seen from pose x (ahead, left), minus the measurement z."""
    c, s = np.cos(x[2]), np.sin(x[2])
    dx, dy = l[0] - x[0], l[1] - x[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy]) - z


def jac_lm(x, l):
    """Blocks of a sighting: 2 x 3 for the pose and 2 x 2 for the landmark (the top two rows of jac)."""
    A, B = jac(x, np.r_[l, 0.0])
    return A[:2, :], B[:2, :2]


def vp_dead_reckoning(vp):
    """Chain the odometry from the origin; put each landmark where its first sighting says it is."""
    X = np.zeros((vp["NP"], 3))
    for a, b, z in vp["VO"]:
        X[b] = compose(X[a], z)
    L, got = np.zeros((vp["NL"], 2)), set()
    for a, j, z in vp["VL"]:
        if j not in got:
            L[j] = compose(X[a], np.r_[z, 0.0])[:2]
            got.add(j)
    return X, L


class LandmarkGraph:
    """Poses and landmarks with odometry and sightings, linearised with numpy arrays instead of a Python loop
    (the same blocks as jac and jac_lm; a loop over 10,000 factors is too slow to repeat hundreds of times).
    odo = [(i, j, z)], sights = [(pose, landmark, z)]. Unknowns: the first n_pose poses, three numbers each,
    then the landmarks that have a sighting, two numbers each, in the order of their first sighting."""

    def __init__(self, odo, sights, n_pose, sig_odo=VP_SIG_ODO, var_sight=VP_VAR_SIGHT, prior=1e6):
        self.nP, self.prior = n_pose, prior
        self.oi = np.array([a for a, _, _ in odo], int)
        self.oj = np.array([b for _, b, _ in odo], int)
        self.oz = np.array([z for _, _, z in odo], float).reshape(-1, 3)
        self.sa = np.array([a for a, _, _ in sights], int)
        self.sl = np.array([j for _, j, _ in sights], int)
        self.sz = np.array([z for _, _, z in sights], float).reshape(-1, 2)
        self.lms = list(dict.fromkeys(self.sl.tolist()))             # landmarks in the order they are first seen
        slot = {j: u for u, j in enumerate(self.lms)}
        self.su = np.array([slot[j] for j in self.sl], int)
        self.Oo, self.Os = np.diag(1 / np.asarray(sig_odo) ** 2), np.eye(2) / var_sight
        self.n = 3 * n_pose + 2 * len(self.lms)

    def _odo(self, X):
        xi, xj = X[self.oi], X[self.oj]
        c, s = np.cos(xi[:, 2]), np.sin(xi[:, 2])
        dx, dy = xj[:, 0] - xi[:, 0], xj[:, 1] - xi[:, 1]
        r = np.stack([c * dx + s * dy - self.oz[:, 0], -s * dx + c * dy - self.oz[:, 1], wrap(xj[:, 2] - xi[:, 2] - self.oz[:, 2])], 1)
        o, e = np.zeros_like(c), np.ones_like(c)
        A = np.stack([np.stack([-c, -s, -s * dx + c * dy], 1), np.stack([s, -c, -c * dx - s * dy], 1), np.stack([o, o, -e], 1)], 1)
        B = np.stack([np.stack([c, s, o], 1), np.stack([-s, c, o], 1), np.stack([o, o, e], 1)], 1)
        return r, A, B

    def _sight(self, X, Lp):
        x, l = X[self.sa], Lp[self.sl]
        c, s = np.cos(x[:, 2]), np.sin(x[:, 2])
        dx, dy = l[:, 0] - x[:, 0], l[:, 1] - x[:, 1]
        r = np.stack([c * dx + s * dy - self.sz[:, 0], -s * dx + c * dy - self.sz[:, 1]], 1)
        A = np.stack([np.stack([-c, -s, -s * dx + c * dy], 1), np.stack([s, -c, -c * dx - s * dy], 1)], 1)
        B = np.stack([np.stack([c, s], 1), np.stack([-s, c], 1)], 1)
        return r, A, B

    def cost(self, X, Lp):
        ro, rs = self._odo(X)[0], self._sight(X, Lp)[0]
        return float(np.einsum("ni,ij,nj->", ro, self.Oo, ro) + np.einsum("ni,ij,nj->", rs, self.Os, rs))

    def system(self, X, Lp, damp=0.0):
        """Lambda (sparse), eta and the cost at poses X and landmarks Lp. damp: Levenberg-Marquardt's lambda."""
        import scipy.sparse as sp
        rows, cols, vals = [], [], []
        eta = np.zeros(self.n)
        cost = 0.0
        k3, k2 = np.arange(3), np.arange(2)
        for (r, A, B), Om, ia, ib, ka, kb in ((self._odo(X), self.Oo, 3 * self.oi, 3 * self.oj, k3, k3),
                                              (self._sight(X, Lp), self.Os, 3 * self.sa, 3 * self.nP + 2 * self.su, k3, k2)):
            if len(r) == 0:
                continue
            cost += float(np.einsum("ni,ij,nj->", r, Om, r))
            AO, BO = np.einsum("nki,kl->nil", A, Om), np.einsum("nki,kl->nil", B, Om)
            for Ja, JO, ix, kx in ((A, AO, ia, ka), (B, BO, ib, kb)):
                np.add.at(eta, (ix[:, None] + kx[None, :]).ravel(), -np.einsum("nil,nl->ni", JO, r).ravel())
            for JO, ix, kx, Jb, iy, ky in ((AO, ia, ka, A, ia, ka), (AO, ia, ka, B, ib, kb), (BO, ib, kb, A, ia, ka), (BO, ib, kb, B, ib, kb)):
                M = np.einsum("nil,nlj->nij", JO, Jb)
                rows.append(np.broadcast_to((ix[:, None] + kx[None, :])[:, :, None], M.shape).ravel())
                cols.append(np.broadcast_to((iy[:, None] + ky[None, :])[:, None, :], M.shape).ravel())
                vals.append(M.ravel())
        rows.append(k3); cols.append(k3); vals.append(np.full(3, float(self.prior)))
        L = sp.coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(self.n, self.n)).tocsc()
        if damp > 0:
            L = L + damp * sp.diags(L.diagonal())
        return L, eta, cost

    def apply(self, X, Lp, d):
        """The poses and landmarks after the step d (a new copy of each)."""
        Xn, Ln = X.copy(), Lp.copy()
        Xn[:self.nP] = oplus(X[:self.nP], d[:3 * self.nP].reshape(-1, 3))
        Ln[self.lms] += d[3 * self.nP:].reshape(-1, 2)
        return Xn, Ln


def solve_as_it_arrives(vp, every=100, max_iters=10, tol=1e-4):
    """Gauss-Newton run as the data arrives: a new pose is placed by its odometry, a new landmark by its first
    sighting, and after every `every` poses everything so far is solved again from the current estimate.
    Returns X, L and a log with one row per batch: poses, landmarks, iterations, cost, largest move of a pose [m]."""
    NP, NL, VO, VL = vp["NP"], vp["NL"], vp["VO"], vp["VL"]
    by_pose = {}
    for s in VL:
        by_pose.setdefault(s[0], []).append(s)
    X, Lp, seen, odo_s, lm_s, log = np.zeros((NP, 3)), np.zeros((NL, 2)), set(), [], [], []
    for k in range(NP):
        if k > 0:
            a, b, z = VO[k - 1]
            X[b] = compose(X[a], z)
            odo_s.append(VO[k - 1])
        for a, j, z in by_pose.get(k, []):
            if j not in seen:
                seen.add(j)
                Lp[j] = compose(X[a], np.r_[z, 0.0])[:2]
            lm_s.append((a, j, z))
        if k % every == every - 1 or k == NP - 1:
            G = LandmarkGraph(odo_s, lm_s, k + 1)
            before = X[:k + 1].copy()
            for it in range(max_iters):
                Lam, eta, cost = G.system(X, Lp)
                d = solve_sparse(Lam, eta)
                X, Lp = G.apply(X, Lp, d)
                if np.linalg.norm(d) < tol:
                    break
            log.append((k + 1, len(seen), it + 1, cost, float(np.linalg.norm(X[:k + 1, :2] - before[:, :2], axis=1).max())))
    return X, Lp, np.array(log)


def min_degree(n, pairs):
    """Greedy "fewest neighbours first" elimination order on the graph of variables 0..n-1 joined by pairs."""
    import heapq
    adj = [set() for _ in range(n)]
    for a, b in pairs:
        adj[a].add(b)
        adj[b].add(a)
    heap = [(len(adj[v]), v) for v in range(n)]
    heapq.heapify(heap)
    alive, order = [True] * n, []
    while heap:
        d, v = heapq.heappop(heap)
        if not alive[v] or d != len(adj[v]):
            continue
        alive[v] = False
        order.append(v)
        nb = list(adj[v])
        for a in nb:
            adj[a].discard(v)
        for ia in range(len(nb)):
            for ib in range(ia + 1, len(nb)):
                if nb[ib] not in adj[nb[ia]]:
                    adj[nb[ia]].add(nb[ib])
                    adj[nb[ib]].add(nb[ia])
        for a in nb:
            heapq.heappush(heap, (len(adj[a]), a))
        adj[v] = set()
    return order


def sym_elim(n, pairs, order):
    """Elimination without numbers: the count of new edges (fill), and each variable's separator,
    which is the list of its neighbours at its turn."""
    adj = [set() for _ in range(n)]
    for a, b in pairs:
        adj[a].add(b)
        adj[b].add(a)
    fill, seps = 0, {}
    for v in order:
        nb = sorted(adj[v])
        seps[v] = nb
        for a in nb:
            adj[a].discard(v)
        for ia in range(len(nb)):
            A = adj[nb[ia]]
            for ib in range(ia + 1, len(nb)):
                if nb[ib] not in A:
                    A.add(nb[ib])
                    adj[nb[ib]].add(nb[ia])
                    fill += 1
        adj[v] = set()
    return fill, seps


def bayes_tree(order, seps):
    """The Bayes tree of an elimination (order and separators from sym_elim), by the Handbook's rule: go through
    the conditionals in reverse elimination order and merge one into its parent's clique when its separator is
    that whole clique. Returns (parent of each variable, cliques, depth); a clique is a dict with its frontal
    variables "F", its separator "S" and the index of its "parent" clique (None for a root)."""
    pos = {v: k for k, v in enumerate(order)}
    par = {v: (min(seps[v], key=lambda u: pos[u]) if seps[v] else None) for v in order}
    cliques, home = [], {}
    for v in reversed(order):
        s = seps[v]
        if not s:
            cliques.append({"F": [v], "S": [], "parent": None})
            home[v] = len(cliques) - 1
            continue
        pc = home[par[v]]
        if set(s) == set(cliques[pc]["F"]) | set(cliques[pc]["S"]):
            cliques[pc]["F"].insert(0, v)
            home[v] = pc
        else:
            cliques.append({"F": [v], "S": list(s), "parent": pc})
            home[v] = len(cliques) - 1
    depth = [0] * len(cliques)
    for k, c in enumerate(cliques):
        if c["parent"] is not None:
            depth[k] = depth[c["parent"]] + 1
    return par, cliques, max(depth) + 1


def assemble_blocks(X, E, prior=1e6):
    """A pose graph's Lambda in block-sparse form: B[a][b] is the 3 x 3 block (a, b), both triangles kept;
    eta is a list of 3-vectors. prior * I is added to the block of pose 0."""
    n = len(X)
    B = [dict() for _ in range(n)]
    eta = [np.zeros(3) for _ in range(n)]
    for i, j, z, Om in E:
        A, Bm = jac(X[i], X[j])
        r = res(X[i], X[j], z)
        AO, BO = A.T @ Om, Bm.T @ Om
        B[i][i] = B[i].get(i, 0) + AO @ A
        B[j][j] = B[j].get(j, 0) + BO @ Bm
        B[i][j] = B[i].get(j, 0) + AO @ Bm
        B[j][i] = B[i][j].T
        eta[i] = eta[i] - AO @ r
        eta[j] = eta[j] - BO @ r
    B[0][0] = B[0][0] + prior * np.eye(3)
    return B, eta


def solve_chol(B, eta, order):
    """Variable elimination on a block-sparse Lambda (from assemble_blocks; B and eta are used up), in the given
    order, then back-substitution. Returns the step as a list of vectors, one per variable."""
    stash = []
    for v in order:
        row = B[v]
        Lc = np.linalg.cholesky(row.pop(v))
        nb = list(row.keys())
        for a in nb:
            del B[a][v]
        d = np.linalg.solve(Lc, eta[v])
        T = [np.linalg.solve(Lc, row[b]) for b in nb]
        for ia, a in enumerate(nb):
            Ta = T[ia].T
            eta[a] = eta[a] - Ta @ d
            Ba = B[a]
            for ib, b in enumerate(nb):
                M = Ta @ T[ib]
                Ba[b] = Ba[b] - M if b in Ba else -M
        stash.append((v, Lc, nb, T, d))
    x = [None] * len(B)
    for v, Lc, nb, T, d in reversed(stash):
        rhs = d.copy()
        for b, M in zip(nb, T):
            rhs -= M @ x[b]
        x[v] = np.linalg.solve(Lc.T, rhs)
    return x


def info_of(F, vars_, dims):
    """Stack linear factors (variables, {v: J_v}, r, Omega) into Lambda and eta over the variables vars_
    (in that order); dims[v] is the size of variable v."""
    off, n = {}, 0
    for v in vars_:
        off[v] = n
        n += dims[v]
    L, e = np.zeros((n, n)), np.zeros(n)
    for vs, Jb, r, Om in F:
        for a in vs:
            sa = slice(off[a], off[a] + dims[a])
            e[sa] -= Jb[a].T @ Om @ r
            for b in vs:
                L[sa, slice(off[b], off[b] + dims[b])] += Jb[a].T @ Om @ Jb[b]
    return L, e


def to_info(F, dims):
    """Each linear factor (variables, {v: J_v}, r, Omega) as (variables, its own small Lambda, its own eta)."""
    return [(tuple(vs),) + info_of([(vs, Jb, r, Om)], vs, dims) for vs, Jb, r, Om in F]


def eliminate(factors, order, dims):
    """Variable elimination on factors in information form (variables, Lambda, eta), in the given order.
    Returns the conditionals {v: (separator, R, T, d)}, meaning R x_v + T x_separator = d, and the factors left."""
    factors, cond = list(factors), {}
    for v in order:
        mine = [f for f in factors if v in f[0]]
        factors = [f for f in factors if v not in f[0]]
        sep = sorted({u for f in mine for u in f[0]} - {v})
        vs = [v] + sep
        off, n = {}, 0
        for u in vs:
            off[u] = n
            n += dims[u]
        L, e = np.zeros((n, n)), np.zeros(n)
        for fv, fl, fe in mine:
            ii = np.concatenate([np.arange(off[u], off[u] + dims[u]) for u in fv])
            L[np.ix_(ii, ii)] += fl
            e[ii] += fe
        dv = dims[v]
        R = np.linalg.cholesky(L[:dv, :dv]).T
        T = np.linalg.solve(R.T, L[:dv, dv:])
        d = np.linalg.solve(R.T, e[:dv])
        cond[v] = (sep, R, T, d)
        if sep:
            factors.append((tuple(sep), L[dv:, dv:] - T.T @ T, e[dv:] - T.T @ d))
    return cond, factors


def backsub(cond, order):
    """Back-substitution through the conditionals of eliminate(), last eliminated first. Returns {v: x_v}."""
    x = {}
    for v in reversed(order):
        sep, R, T, d = cond[v]
        s = np.concatenate([x[u] for u in sep]) if sep else np.zeros(0)
        x[v] = np.linalg.solve(R, d - (T @ s if sep else 0))
    return x


def res_br(x, l, z):
    """Residual of a bearing and range (z) of the landmark l seen from the pose x."""
    dx, dy = l[0] - x[0], l[1] - x[1]
    return np.array([wrap(np.arctan2(dy, dx) - x[2] - z[0]), np.hypot(dx, dy) - z[1]])


def jac_br(x, l):
    """Jacobians of res_br with respect to the pose (2 x 3) and to the landmark (2 x 2)."""
    dx, dy = l[0] - x[0], l[1] - x[1]
    q = dx * dx + dy * dy
    s = np.sqrt(q)
    return (np.array([[dy / q, -dx / q, -1.0], [-dx / s, -dy / s, 0.0]]), np.array([[-dy / q, dx / q], [dx / s, dy / s]]))


def planar_problem():
    """The small landmark problem of the series (GTSAM's PlanarSLAMExample, a simulated example): three poses and
    two landmarks. Variables 0, 1, 2 are the poses x1, x2, x3 and 3, 4 the landmarks l1, l2. Returns a namespace:
    names, dims, pairs, order (l1, l2, x1, x2, x3: the Handbook's), off (where each variable starts in the
    13-vector), sig, odo, br (the measurements), V0 (GTSAM's wrong starting guess), truth, and
    factors(V, br=None, odo=None): the six factors linearised at V, as (variables, {v: J_v}, r, Omega)."""
    from types import SimpleNamespace
    sig = dict(prior=np.array([0.3, 0.3, 0.1]), odo=np.array([0.2, 0.2, 0.1]), br=np.array([0.1, 0.2]))
    odo0 = [(0, 1, np.array([2.0, 0, 0])), (1, 2, np.array([2.0, 0, 0]))]
    br0 = [(0, 3, np.array([np.radians(45), np.sqrt(8.0)])), (1, 3, np.array([np.radians(90), 2.0])), (2, 4, np.array([np.radians(90), 2.0]))]
    V0 = {0: np.array([-0.25, 0.20, 0.15]), 1: np.array([2.30, 0.10, -0.20]), 2: np.array([4.10, 0.10, 0.10]), 3: np.array([1.80, 2.10]), 4: np.array([4.10, 1.80])}

    def factors(V, br=None, odo=None):
        F = [((0,), {0: np.eye(3)}, np.r_[V[0][:2], wrap(V[0][2])], np.diag(1 / sig["prior"] ** 2))]
        for i, j, z in (odo0 if odo is None else odo):
            F.append(((i, j), dict(zip((i, j), jac(V[i], V[j]))), res(V[i], V[j], z), np.diag(1 / sig["odo"] ** 2)))
        for i, l, z in (br0 if br is None else br):
            F.append(((i, l), dict(zip((i, l), jac_br(V[i], V[l]))), res_br(V[i], V[l], z), np.diag(1 / sig["br"] ** 2)))
        return F

    return SimpleNamespace(names={0: "x1", 1: "x2", 2: "x3", 3: "l1", 4: "l2"}, dims={0: 3, 1: 3, 2: 3, 3: 2, 4: 2},
                           pairs=[(0, 1), (1, 2), (0, 3), (1, 3), (2, 4)], order=[3, 4, 0, 1, 2], off=(0, 3, 6, 9, 11, 13),
                           sig=sig, odo=odo0, br=br0, V0=V0, truth={0: [0, 0], 1: [2, 0], 2: [4, 0], 3: [2, 2], 4: [4, 2]}, factors=factors)


def five_pose_problem():
    """The five poses of video 3 as a namespace: P (INTEL's poses 4 to 8), edges, Om = diag(50, 50, 100),
    E5 (measurements computed from P, so noise-free), Pn (P plus seeded noise: a linearisation point away from
    the answer), dims, and F5: the five factors and the prior on x0, linearised at Pn, as
    (variables, {v: J_v}, r, Omega)."""
    from types import SimpleNamespace
    P = load_g2o("INTEL")[0][4:9].copy()
    edges = [(0, 1), (1, 2), (2, 3), (3, 4), (1, 4)]
    Om = np.diag([50.0, 50.0, 100.0])
    E5 = [(i, j, hfun(P[i], P[j]), Om) for i, j in edges]
    Pn = P + np.random.default_rng(20261126).normal(0, [0.05, 0.05, 0.03], (5, 3))
    F5 = [((i, j), dict(zip((i, j), jac(Pn[i], Pn[j]))), res(Pn[i], Pn[j], z), O) for i, j, z, O in E5]
    F5.append(((0,), {0: np.eye(3)}, Pn[0] - P[0], 1e6 * np.eye(3)))
    return SimpleNamespace(P=P, Pn=Pn, E5=E5, F5=F5, dims={k: 3 for k in range(7)}, edges=edges, Om=Om)


def drone_standin():
    """A linear stand-in for a drone, SIMULATED (seed 0): one axis; per camera frame the state is position,
    velocity and accelerometer bias; 400 frames at 20 Hz; ten IMU samples (200 Hz, EuRoC's accelerometer noise
    density 2.0e-3 and bias random walk 3.0e-3) are one motion factor between two frames; the position is
    measured at every frame with sigma 0.05 m. Returns a namespace: NS, Tc, dt, per, sa, sba, sz, Fk, Qk, Prior0,
    xt (the true states), zc (the measured positions), xf and Pf (its Kalman filter), and
    chain(N, z, prior=Prior0): Lambda and eta of the first N frames as a factor graph."""
    from types import SimpleNamespace
    sa, sba, sz = 2.0e-3, 3.0e-3, 0.05
    dt, per = 0.005, 10
    Tc, NS = dt * per, 400
    F1 = np.array([[1, dt, -0.5 * dt * dt], [0, 1, -dt], [0, 0, 1.0]])
    G1 = np.array([[0.5 * dt * dt, 0], [dt, 0], [0, 1.0]])
    Q1 = G1 @ np.diag([sa ** 2 / dt, sba ** 2 * dt]) @ G1.T
    Fk, Qk = np.eye(3), np.zeros((3, 3))
    for _ in range(per):
        Qk = F1 @ Qk @ F1.T + Q1
        Fk = F1 @ Fk
    Prior0 = np.diag([1e-4, 1e-3, 1e-1])
    rng = np.random.default_rng(0)
    xt = np.zeros((NS, 3))
    xt[0] = rng.multivariate_normal(np.zeros(3), Prior0)
    Lq = np.linalg.cholesky(Qk)
    for k in range(NS - 1):
        xt[k + 1] = Fk @ xt[k] + Lq @ rng.normal(size=3)
    zc = xt[:, 0] + sz * rng.normal(size=NS)
    Hm = np.array([[1.0, 0, 0]])
    xf, Pf = np.zeros((NS, 3)), np.zeros((NS, 3, 3))
    x, P = np.zeros(3), Prior0.copy()
    for k in range(NS):
        if k > 0:
            x, P = Fk @ x, Fk @ P @ Fk.T + Qk
        K = P @ Hm.T / (Hm @ P @ Hm.T + sz ** 2)
        x, P = x + (K * (zc[k] - x[0])).ravel(), (np.eye(3) - K @ Hm) @ P
        xf[k], Pf[k] = x, P

    def chain(N, z, prior=Prior0):
        L, e = np.zeros((3 * N, 3 * N)), np.zeros(3 * N)
        Qi = np.linalg.inv(Qk)
        L[:3, :3] += np.linalg.inv(prior)
        for k in range(N - 1):
            Jm = np.zeros((3, 3 * N))
            Jm[:, 3 * k:3 * k + 3], Jm[:, 3 * k + 3:3 * k + 6] = -Fk, np.eye(3)
            L += Jm.T @ Qi @ Jm
        for k in range(N):
            L[3 * k, 3 * k] += 1 / sz ** 2
            e[3 * k] += z[k] / sz ** 2
        return L, e

    return SimpleNamespace(NS=NS, Tc=Tc, dt=dt, per=per, sa=sa, sba=sba, sz=sz, Fk=Fk, Qk=Qk, Prior0=Prior0, xt=xt, zc=zc, xf=xf, Pf=Pf, chain=chain)


# ---------------------------------------------------------------- a chain of poses with position fixes (videos 12 and 13)
def exercise_data(name):
    """A file of docs/exercises/data, found by walking up from the notebook's directory."""
    for p in [Path.cwd(), *Path.cwd().parents]:
        if (p / "data" / name).exists() and p.name == "exercises":
            return p / "data" / name
        if (p / "docs" / "exercises" / "data" / name).exists():
            return p / "docs" / "exercises" / "data" / name
    raise FileNotFoundError(f"docs/exercises/data/{name} not found above {Path.cwd()}")


def chain_blocks(X, Z):
    """Every odometry factor of a chain at once: residuals r (N-1, 3) and the blocks A, B (N-1, 3, 3) of res and jac."""
    c, s = np.cos(X[:-1, 2]), np.sin(X[:-1, 2])
    dx, dy = X[1:, 0] - X[:-1, 0], X[1:, 1] - X[:-1, 1]
    r = np.c_[c * dx + s * dy - Z[:, 0], -s * dx + c * dy - Z[:, 1], wrap(X[1:, 2] - X[:-1, 2] - Z[:, 2])]
    A = np.zeros((len(Z), 3, 3))
    B = np.zeros((len(Z), 3, 3))
    A[:, 0, 0], A[:, 0, 1], A[:, 0, 2] = -c, -s, -s * dx + c * dy
    A[:, 1, 0], A[:, 1, 1], A[:, 1, 2] = s, -c, -c * dx - s * dy
    A[:, 2, 2] = -1.0
    B[:, 0, 0], B[:, 0, 1], B[:, 1, 0], B[:, 1, 1], B[:, 2, 2] = c, s, -s, c, 1.0
    return r, A, B


def chain_assemble(X, Z, Om_odo, ok, z, sigma, weight=None):
    """Lambda and eta of a chain: odometry between consecutive poses (information Om_odo) and a position fix z[k] with
    standard deviation sigma per axis on every pose where ok[k] is True. The fix's residual is position minus fix, its
    Jacobian is [I | 0], so it adds weight / sigma^2 to x and y of its pose's block and nothing to the heading.
    Lambda comes back as its diagonal blocks Dg (N, 3, 3) and the blocks above them Up (N-1, 3, 3); eta is (N, 3).
    weight: a function of the fix's normalized residual s = |r| / sigma (video 13); None for plain least squares.
    Also returns chi-square (unweighted) and the weights."""
    N = len(X)
    r, A, B = chain_blocks(X, Z)
    Om = np.broadcast_to(Om_odo, (N - 1, 3, 3))
    AO, BO = np.einsum("kji,kjl->kil", A, Om), np.einsum("kji,kjl->kil", B, Om)
    Dg, eta = np.zeros((N, 3, 3)), np.zeros((N, 3))
    Dg[:-1] += AO @ A
    Dg[1:] += BO @ B
    Up = AO @ B
    eta[:-1] -= np.einsum("kij,kj->ki", AO, r)
    eta[1:] -= np.einsum("kij,kj->ki", BO, r)
    chi = float(np.einsum("ki,kij,kj->", r, Om, r))
    rg = X[ok, :2] - z[ok]
    s = np.linalg.norm(rg, axis=1) / sigma
    w = np.ones(len(rg)) if weight is None else np.asarray(weight(s), float)
    stamp = np.diag([1.0, 1.0, 0.0]) / sigma ** 2
    Dg[ok] += w[:, None, None] * stamp
    eta[ok, :2] -= w[:, None] * rg / sigma ** 2
    return Dg, Up, eta, chi + float((s ** 2).sum()), w


def solve_banded(Dg, Up, eta):
    """Solve the block-tridiagonal system of a chain by banded Cholesky. Raises numpy.linalg.LinAlgError if Lambda is not positive definite."""
    from scipy.linalg import solveh_banded
    N = len(Dg)
    ab = np.zeros((6, 3 * N))
    for a in range(3):
        for b in range(a + 1):
            ab[a - b, b::3] = Dg[:, a, b]
    for a in range(3):
        for b in range(3):
            ab[3 + a - b, b:3 * (N - 1):3] = Up[:, b, a]
    return solveh_banded(ab, eta.ravel(), lower=True).reshape(N, 3)


def lay_over(Xo, ok, z):
    """A chained odometry path laid over the fixes: one rotation and one shift (a rigid fit), nothing else."""
    a, b = Xo[ok, :2], z[ok]
    U, _, Vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    Rm = (U @ Vt).T
    if np.linalg.det(Rm) < 0:
        Rm = (U @ np.diag([1.0, -1.0]) @ Vt).T
    return np.c_[(Xo[:, :2] - a.mean(0)) @ Rm.T + b.mean(0), Xo[:, 2] + np.arctan2(Rm[1, 0], Rm[0, 0])]


# ---------------------------------------------------------------- robust factors (video 13)
def normalized_residuals(X, E):
    """s = sqrt(r^T Omega r) for every factor: the length of its residual in units of its own standard deviation."""
    out = np.empty(len(E))
    for k, (i, j, z, Om) in enumerate(E):
        r = res(X[i], X[j], z)
        out[k] = np.sqrt(r @ Om @ r)
    return out


def assemble_sparse_weighted(X, E, weights, prior=1e6):
    """assemble_sparse with the Omega of factor k multiplied by weights[k] (iteratively reweighted least squares)."""
    return assemble_sparse(X, [(i, j, z, w * Om) for (i, j, z, Om), w in zip(E, weights)], prior=prior)



# ---------------------------------------------------------------- video 7: the triangle, the whitened Jacobian, explicit inverses
def pose_factors(X, E, x0_prior, prior=1e6):
    """A pose graph linearised at X as a list of linear factors (vars, {v: J_v}, r, Omega): one per measurement,
    and last in the list a prior that holds pose 0 at x0_prior with information prior * I."""
    r0 = np.r_[X[0, :2] - x0_prior[:2], wrap(X[0, 2] - x0_prior[2])]
    F = []
    for i, j, z, Om in E:
        A, B = jac(X[i], X[j])
        F.append(((i, j), {i: A, j: B}, res(X[i], X[j], z), Om))
    F.append(((0,), {0: np.eye(3)}, r0, prior * np.eye(3)))
    return F


def stack_triangle(cond, order, dims):
    """The conditionals (R, T, d) of an elimination as one upper-triangular matrix and one vector, the variables in
    elimination order. Also returns perm, the indices that put Lambda's rows and columns into that order."""
    off, n = {}, 0
    for v in order:
        off[v] = n
        n += dims[v]
    R, d = np.zeros((n, n)), np.zeros(n)
    for v in order:
        sep, Rv, Tv, dv = cond[v]
        R[off[v]:off[v] + dims[v], off[v]:off[v] + dims[v]] = Rv
        c = 0
        for u in sep:
            R[off[v]:off[v] + dims[v], off[u]:off[u] + dims[u]] = Tv[:, c:c + dims[u]]
            c += dims[u]
        d[off[v]:off[v] + dims[v]] = dv
    start = lambda v: sum(dims[u] for u in sorted(dims) if u < v)
    perm = np.concatenate([np.arange(start(v), start(v) + dims[v]) for v in order])
    return R, d, perm


def whitened(X, E, x0_prior=None, prior=1e6):
    """The whitened Jacobian and residual of a pose graph: every measurement's rows multiplied by a square root W of
    its Omega (W^T W = Omega), stacked; the prior on pose 0 is the last three rows. Lambda = Jw^T Jw, eta = -Jw^T rw."""
    n = len(X)
    Jw, rw = np.zeros((3 * len(E) + 3, 3 * n)), np.zeros(3 * len(E) + 3)
    for k, (i, j, z, Om) in enumerate(E):
        A, B = jac(X[i], X[j])
        W = np.linalg.cholesky(Om).T
        Jw[3 * k:3 * k + 3, 3 * i:3 * i + 3], Jw[3 * k:3 * k + 3, 3 * j:3 * j + 3] = W @ A, W @ B
        rw[3 * k:3 * k + 3] = W @ res(X[i], X[j], z)
    Jw[-3:, :3] = np.sqrt(prior) * np.eye(3)
    if x0_prior is not None:
        rw[-3:] = np.sqrt(prior) * np.r_[X[0, :2] - x0_prior[:2], wrap(X[0, 2] - x0_prior[2])]
    return Jw, rw


def solve_inv(B, eta, order):
    """The same elimination as solve_chol, written as the textbook Schur complement with an explicit inverse of each
    pivot block. In exact arithmetic the two are the same."""
    stash = []
    for v in order:
        row = B[v]
        inv = np.linalg.inv(row.pop(v))
        nb = list(row.keys())
        ev = eta[v]
        for a in nb:
            del B[a][v]
        for a in nb:
            Wa = row[a].T @ inv
            eta[a] = eta[a] - Wa @ ev
            Ba = B[a]
            for b in nb:
                M = Wa @ row[b]
                Ba[b] = Ba[b] - M if b in Ba else -M
        stash.append((v, inv, nb, [row[b] for b in nb], ev))
    x = [None] * len(B)
    for v, inv, nb, blocks, ev in reversed(stash):
        rhs = ev.copy()
        for b, M in zip(nb, blocks):
            rhs -= M @ x[b]
        x[v] = inv @ rhs
    return x


# ---------------------------------------------------------------- the same pose graph as arrays, for loops of many hundred iterations (video 13)
def as_arrays(E):
    """A list of measurements (i, j, z, Omega) as four arrays, for the two vectorised functions below."""
    return (np.array([e[0] for e in E]), np.array([e[1] for e in E]), np.array([e[2] for e in E]), np.array([e[3] for e in E]))


def residuals_fast(X, G):
    """res for every measurement at once: (m, 3). G = as_arrays(E)."""
    I, J, Zm, _ = G
    c, s = np.cos(X[I, 2]), np.sin(X[I, 2])
    dx, dy = X[J, 0] - X[I, 0], X[J, 1] - X[I, 1]
    return np.c_[c * dx + s * dy - Zm[:, 0], -s * dx + c * dy - Zm[:, 1], wrap(X[J, 2] - X[I, 2] - Zm[:, 2])]


def normalized_fast(X, G):
    """normalized_residuals, vectorised: s = sqrt(r^T Omega r) for every measurement."""
    r = residuals_fast(X, G)
    return np.sqrt(np.einsum("ki,kij,kj->k", r, G[3], r))


def assemble_fast(X, G, weights=None, prior=1e6):
    """assemble_sparse_weighted, vectorised: the same Lambda (scipy sparse) and eta. weights: one per measurement, or None."""
    import scipy.sparse as sp
    I, J, Zm, Om = G
    n, m = len(X), len(I)
    if weights is not None:
        Om = Om * np.asarray(weights, float)[:, None, None]
    c, s = np.cos(X[I, 2]), np.sin(X[I, 2])
    dx, dy = X[J, 0] - X[I, 0], X[J, 1] - X[I, 1]
    r = np.c_[c * dx + s * dy - Zm[:, 0], -s * dx + c * dy - Zm[:, 1], wrap(X[J, 2] - X[I, 2] - Zm[:, 2])]
    A, B = np.zeros((m, 3, 3)), np.zeros((m, 3, 3))
    A[:, 0, 0], A[:, 0, 1], A[:, 0, 2] = -c, -s, -s * dx + c * dy
    A[:, 1, 0], A[:, 1, 1], A[:, 1, 2] = s, -c, -c * dx - s * dy
    A[:, 2, 2] = -1.0
    B[:, 0, 0], B[:, 0, 1], B[:, 1, 0], B[:, 1, 1], B[:, 2, 2] = c, s, -s, c, 1.0
    AO, BO = np.einsum("kji,kjl->kil", A, Om), np.einsum("kji,kjl->kil", B, Om)
    k3 = np.arange(3)
    rr, cc = np.repeat(k3, 3)[None, :], np.tile(k3, 3)[None, :]
    rows = np.concatenate([3 * I[:, None] + rr, 3 * I[:, None] + rr, 3 * J[:, None] + rr, 3 * J[:, None] + rr]).ravel()
    cols = np.concatenate([3 * I[:, None] + cc, 3 * J[:, None] + cc, 3 * I[:, None] + cc, 3 * J[:, None] + cc]).ravel()
    vals = np.concatenate([(AO @ A).reshape(m, 9), (AO @ B).reshape(m, 9), (BO @ A).reshape(m, 9), (BO @ B).reshape(m, 9)]).ravel()
    eta = np.zeros((n, 3))
    np.add.at(eta, I, -np.einsum("kij,kj->ki", AO, r))
    np.add.at(eta, J, -np.einsum("kij,kj->ki", BO, r))
    L = sp.coo_matrix((np.r_[vals, np.full(3, float(prior))], (np.r_[rows, k3], np.r_[cols, k3])), shape=(3 * n, 3 * n)).tocsc()
    return L, eta.ravel()

"""Helpers for the GTSAM-first factor-graph exercises (notebooks 19 to 24).

Kept small on purpose: the GTSAM calls are what the exercises ask you to write yourself.
Install: uv pip install gtsam==4.2.2 "numpy<2" (the version these notebooks were run with).
"""
import numpy as np


def agree(name, a, b, tol):
    """Print the largest difference between two results and stop if it is above tol."""
    d = float(np.max(np.abs(np.asarray(a, float) - np.asarray(b, float))))
    print(f"  {name}: differ by at most {d:.2g} (allowed {tol:g})")
    assert d <= tol, name


def rms(v):
    return float(np.sqrt(np.mean(np.asarray(v, float) ** 2)))


def intel(noise="uniform", prior_sigma=1e-3):
    """The Intel Research Lab pose graph (real) with a prior on pose 0: (graph, initial values, edges).
    noise="uniform" gives every measurement the same sigmas, (0.1 m, 0.1 m, 0.05 rad), an assumption of
    these notebooks; noise="file" keeps the information matrices typed in the file, which are very uneven
    and make GTSAM's solvers struggle (notebook 20). initial values: the odometry chained from pose 0."""
    import gtsam
    from fg_tools import data_dir
    raw, _ = gtsam.readG2o(str(data_dir() / "input_INTEL_g2o.g2o"), False)
    model = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.05]))
    graph, edges = gtsam.NonlinearFactorGraph(), {}
    for i in range(raw.size()):
        f = raw.at(i)
        a, b = f.keys()
        if noise == "uniform":
            f = gtsam.BetweenFactorPose2(a, b, f.measured(), model)
        graph.add(f)
        edges.setdefault((a, b), f)
    initial, pose, k = gtsam.Values(), gtsam.Pose2(), 0
    initial.insert(0, pose)
    while (k, k + 1) in edges:
        pose = pose.compose(edges[(k, k + 1)].measured())
        k += 1
        initial.insert(k, pose)
    graph.add(gtsam.PriorFactorPose2(0, gtsam.Pose2(), gtsam.noiseModel.Isotropic.Sigma(3, prior_sigma)))
    return graph, initial, edges


def pose3(R, t):
    import gtsam
    return gtsam.Pose3(gtsam.Rot3(np.asarray(R, float)), np.asarray(t, float))


def positions(values, keys):
    return np.array([values.atPose3(k).translation() for k in keys])


def rigid_align(est, ref):
    """est (n, 3) moved by the one rotation and translation that brings it closest to ref."""
    a, b = est - est.mean(0), ref - ref.mean(0)
    U, _, Vt = np.linalg.svd(a.T @ b)
    R = U @ np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return a @ R + ref.mean(0)


def ate(est, ref):
    """Root-mean-square position error after the best rigid alignment [m]."""
    return rms(np.linalg.norm(rigid_align(est, ref) - ref, axis=1))


GT_URL = ("https://huggingface.co/datasets/ori-drs/newer_college_dataset/resolve/main/2021-ouster-os0-128-alphasense/"
          "collection%201%20-%20newer%20college/ground_truth/tum_format/gt-nc-stairs.csv")


def ncd_stairs_gt(stamps):
    """Ground truth of the Newer College "stairs" recording (CC BY-NC-SA 4.0, not in this repo) at the given
    stamps, as a list of gtsam.Pose3 of the LiDAR's sensor frame. Read from $NCD_STAIRS_GT, data/ next to the
    notebook, or ~/datasets/newer_college_gt/; downloaded once (100 kB) if none of them has it."""
    import os
    import urllib.request
    from pathlib import Path
    from scipy.spatial.transform import Rotation, Slerp
    places = [os.environ.get("NCD_STAIRS_GT"), Path.cwd() / "data" / "gt-nc-stairs.csv",
              Path.home() / "datasets" / "newer_college_gt" / "gt-nc-stairs.csv"]
    path = next((Path(p) for p in places if p and Path(p).exists()), None)
    if path is None:
        path = places[1]
        path.parent.mkdir(exist_ok=True)
        urllib.request.urlretrieve(GT_URL, path)
    g = np.loadtxt(path, comments="#")
    t = np.clip(stamps, g[0, 0], g[-1, 0])
    R = Slerp(g[:, 0], Rotation.from_quat(g[:, 4:8]))(t).as_matrix()
    p = np.stack([np.interp(t, g[:, 0], g[:, c]) for c in (1, 2, 3)], 1)
    return [pose3(R[i], p[i]) for i in range(len(t))]

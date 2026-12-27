#!/usr/bin/env python3
"""Recorded runs of GTSAM's iSAM2 for fg/10_isam2_exercises.ipynb  ->  isam2_10.npz

    python make_isam2_10.py            (gtsam 4.2.x, a few minutes; run from this directory)

One ISAM2.update per pose, relinearizeSkip = 1, and after every update the number of variables that were
re-eliminated and relinearised is recorded. Two real data sets from ../../../data/slam:

  intel   the Intel Research Lab pose graph, threshold 0.1: intel_reel, intel_relin, and intel_reach (how far
          back the longest loop closure added at that pose reaches, 0 for none)
  vp      Victoria Park, thresholds 0.1 and 0.01: vp_reel, vp_relin, vp_nvar (variables in the map at that
          update), vp_reel_tight. A sighting (x, y) in the robot's frame is given to GTSAM as a bearing and a
          range with sigma (0.632 / range, 0.632), which is the file's covariance 0.4 I to first order.

The counts depend on the GTSAM version: these are from gtsam 4.2.2, the version the video used. With the
4.3.0 wheel the default (Cholesky) iSAM2 stops on the Intel file with an IndeterminateSystemException at
pose 12, and with QR factorisation it runs but re-eliminates slightly different numbers of variables.
"""
import sys
from pathlib import Path

import numpy as np

import gtsam
from gtsam.symbol_shorthand import L, X

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "fg"))
import os
os.chdir(HERE)
from fg_tools import load_g2o, load_victoria_park  # noqa: E402

D = gtsam.noiseModel.Diagonal


def stream(n_pose, new_at, threshold):
    prm = gtsam.ISAM2Params()
    prm.setRelinearizeThreshold(threshold)
    prm.relinearizeSkip = 1
    isam, est = gtsam.ISAM2(prm), gtsam.Values()
    reel, relin, nvar = [], [], []
    for k in range(n_pose):
        ng, nv = new_at(k, est)
        r = isam.update(ng, nv)
        est = isam.calculateEstimate()
        reel.append(r.getVariablesReeliminated())
        relin.append(r.getVariablesRelinearized())
        nvar.append(est.size())
    return np.array(reel), np.array(relin), np.array(nvar)


# ---- INTEL: the file's information matrices as typed, which is the frame GTSAM's BetweenFactor uses
X0, E, _ = load_g2o("INTEL")
NI = len(X0)
by_k = {}
for i, j, z, Om in E:
    by_k.setdefault(max(i, j), []).append((i, j, z, Om))
reach = np.zeros(NI, int)
for i, j, z, Om in E:
    if abs(i - j) > 1:
        reach[max(i, j)] = max(reach[max(i, j)], abs(i - j))


def intel_new(k, est):
    ng, nv = gtsam.NonlinearFactorGraph(), gtsam.Values()
    if k == 0:
        ng.add(gtsam.PriorFactorPose2(X(0), gtsam.Pose2(*X0[0]), D.Sigmas(np.full(3, 1e-3))))
        nv.insert(X(0), gtsam.Pose2(*X0[0]))
    for i, j, z, Om in by_k.get(k, []):
        if j == i + 1:
            nv.insert(X(k), est.atPose2(X(i)).compose(gtsam.Pose2(*z)))
        ng.add(gtsam.BetweenFactorPose2(X(i), X(j), gtsam.Pose2(*z), gtsam.noiseModel.Gaussian.Information(Om)))
    return ng, nv


i_reel, i_relin, _ = stream(NI, intel_new, 0.1)
print("intel", i_reel.mean(), i_reel.max(), flush=True)

# ---- Victoria Park
vp = load_victoria_park()
NP, VO, VL = vp["NP"], vp["VO"], vp["VL"]
by_pose = {}
for a, j, z in VL:
    by_pose.setdefault(a, []).append((a, j, z))
odo_noise = D.Sigmas(np.array([1e-2, 2e-3, 2e-3]))                     # the file: covariance diag(1e-4, 4e-6, 4e-6)
S_LM = float(np.sqrt(0.4))                                             # the file: sighting covariance 0.4 I


def vp_new(k, est):
    ng, nv = gtsam.NonlinearFactorGraph(), gtsam.Values()
    if k == 0:
        ng.add(gtsam.PriorFactorPose2(X(0), gtsam.Pose2(), D.Sigmas(np.full(3, 1e-3))))
        pk = gtsam.Pose2()
    else:
        a, b, z = VO[k - 1]
        pk = est.atPose2(X(a)).compose(gtsam.Pose2(*z))
        ng.add(gtsam.BetweenFactorPose2(X(a), X(b), gtsam.Pose2(*z), odo_noise))
    nv.insert(X(k), pk)
    for a, j, z in by_pose.get(k, []):
        rng_ = float(np.hypot(z[0], z[1]))
        if not (est.exists(L(j)) or nv.exists(L(j))):
            nv.insert(L(j), pk.transformFrom(np.array(z, float)))
        ng.add(gtsam.BearingRangeFactor2D(X(a), L(j), gtsam.Rot2(float(np.arctan2(z[1], z[0]))), rng_, D.Sigmas(np.array([S_LM / rng_, S_LM]))))
    return ng, nv


v_reel, v_relin, v_nvar = stream(NP, vp_new, 0.1)
print("vp 0.1", v_reel.mean(), v_reel.max(), v_reel.sum(), flush=True)
t_reel, _, _ = stream(NP, vp_new, 0.01)
print("vp 0.01", t_reel.sum(), flush=True)
np.savez_compressed(HERE / "isam2_10.npz", intel_reel=i_reel.astype(np.int32), intel_relin=i_relin.astype(np.int32), intel_reach=reach.astype(np.int32),
                    vp_reel=v_reel.astype(np.int32), vp_relin=v_relin.astype(np.int32), vp_nvar=v_nvar.astype(np.int32), vp_reel_tight=t_reel.astype(np.int32))
print("wrote isam2_10.npz")

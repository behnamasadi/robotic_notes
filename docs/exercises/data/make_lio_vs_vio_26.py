#!/usr/bin/env python3
"""Makes lio_vs_vio_26.npz for 26_lio_vs_vio_exercises.ipynb. The notebook only needs the .npz.

It comes from the rig of video 26 (youtube-creator, videos/lio_vs_vio/proto/lidar_sim.py and lv_facts.py), which
executes the set-up cells of docs/lidar_inertial_odometry.ipynb (the room, the motion, the LiDAR) and takes the
camera from docs/vio_observability.ipynb. The seeds are the video's.

REAL (EuRoC MH_01):
  R60, p60, R59, p59    the IMU's ground-truth pose 60 s into the flight, and 0.1 s before it (world frame, origin at the start)
  fu, fv, cu, cv, width, height, R_IC, p_IC   cam0's intrinsics and its mounting on the IMU (sensor.yaml)
  baseline              distance between cam0 and cam1 [m], from their two sensor.yaml files
  rate_max_deg          the fastest turn of the flight [deg/s]
SIMULATED:
  lo, hi                the two corners of the box room [m]
  sweep_box, sweep_corr the LiDAR sweep ending at 60 s, in the box room and with the two end walls removed: its points
                        in the IMU frame at 60 s, already deskewed with the true poses, with 2 cm of range noise
  texture, texture_corr the texture points painted on the walls, 2 per square metre (box room / corridor), world frame
  keep10, keep03        which texture points of the box room are left when 10 % / 3 % are kept
  t_scan, sig_r         length of a sweep [s], range noise [m]

    python make_lio_vs_vio_26.py <youtube-creator>/videos <robotic_notes>/data/euroc/MH_01_easy/mav0      (numpy only)
"""
import json
import re
import sys
from pathlib import Path
import numpy as np

VIDEOS, MAV0 = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
sys.path.insert(0, str(VIDEOS / "lio_vs_vio" / "proto"))

# The source notebooks read EuRoC from two fixed paths on the author's machine. Send both to the copy given here.
# They count time from the first IMU stamp and start the flight at the first ground-truth sample at or after 40 s.
# In the copy given here one sample lies on 40 s exactly (to float rounding); in the IMU file the video was made
# with, the start was the next sample, 5 ms later. START_NS moves the first IMU stamp by a microsecond so that the
# start is the video's sample. With it the numbers of the video's lv_facts.json come out to the last digit.
START_NS = 1000
_loadtxt = np.loadtxt


def _loadtxt_here(fname, *a, **kw):
    m = re.search(r"mav0/(.+)$", str(fname))
    out = _loadtxt(MAV0 / m.group(1) if m and not Path(fname).exists() else fname, *a, **kw)
    if m and m.group(1) == "imu0/data.csv" and kw.get("dtype") is np.int64:
        out = out + START_NS
    return out


np.loadtxt = _loadtxt_here
from lidar_sim import S          # noqa: E402
np.loadtxt = _loadtxt

TR, ks, BOX, CORR, lo, hi = S["TR"], S["ks"], S["BOX"], S["CORR"], S["lo"], S["hi"]
KK = ks[np.argmin(np.abs(TR["t"][ks] - 60.0))]           # the instant of lv_facts.py
K1 = KK - 20                                             # 0.1 s earlier, at 200 Hz


def texture(planes, density, seed=5):                    # as lv_facts.texture
    rng = np.random.default_rng(seed)
    pts = []
    for n, c in planes:
        a = int(np.argmax(np.abs(n)))
        o = [i for i in range(3) if i != a]
        m = rng.poisson(density * (hi[o[0]] - lo[o[0]]) * (hi[o[1]] - lo[o[1]]))
        X = np.empty((m, 3))
        X[:, a] = c * n[a]
        for i in o:
            X[:, i] = rng.uniform(lo[i], hi[i], m)
        pts.append(X)
    return np.vstack(pts)


def cam_T(cam):
    txt = (MAV0 / cam / "sensor.yaml").read_text()
    data = txt.split("data:")[1].split("]")[0].strip(" [\n")
    return np.array([float(x) for x in data.replace("\n", " ").split(",")]).reshape(4, 4)


F = texture(BOX, 2.0)
rng = np.random.default_rng(9)                           # the three draws of lv_facts.py, in its order
rng.random(len(F)); keep10 = rng.random(len(F)) < 0.1; keep03 = rng.random(len(F)) < 0.03
out = dict(
    R60=TR["R"][KK], p60=TR["p"][KK], R59=TR["R"][K1], p59=TR["p"][K1],
    fu=S["fu"], fv=S["fv"], cu=S["cu"], cv=S["cv"], width=S["WIDTH"], height=S["HEIGHT"], R_IC=S["R_IC"], p_IC=S["p_IC"],
    baseline=np.linalg.norm(cam_T("cam1")[:3, 3] - cam_T("cam0")[:3, 3]),
    rate_max_deg=np.degrees(np.linalg.norm(TR["om"], axis=1).max()),
    lo=lo, hi=hi,
    sweep_box=S["sweep"](KK, BOX, np.random.default_rng(4))[2], sweep_corr=S["sweep"](KK, CORR, np.random.default_rng(4))[2],
    texture=F, texture_corr=texture(CORR, 2.0), keep10=keep10, keep03=keep03,
    t_scan=S["T_SCAN"], sig_r=S["SIG_R"])
np.savez_compressed(Path(__file__).resolve().parent / "lio_vs_vio_26.npz", **out)
facts = json.loads((VIDEOS / "lio_vs_vio" / "proto" / "lv_facts.json").read_text())      # the same sample as the video's?
assert abs(100 * np.linalg.norm(out["p60"] - out["p59"]) - facts["baseline between the frames (cm)"]) < 1e-9
for k, v in out.items():
    print(f"  {k:13s} {np.shape(v)}")

#!/usr/bin/env python3
"""Makes gps_odometry_12.npz for fg/12_gps_odometry_exercises.ipynb and fg/13_robust_factors_exercises.ipynb.
The notebooks only need the .npz.

It comes from the rig of video 12 (youtube-creator, videos/gps_odometry/proto/go_facts.py), which reads session
2012-01-08 of the University of Michigan North Campus Long-Term dataset (NCLT; Carlevaris-Bianco, Ushani & Eustice,
IJRR 2016, http://robots.engin.umich.edu/nclt/): groundtruth_2012-01-08.csv, sensor_data/gps.csv and
sensor_data/odometry_mu.csv. Everything in the file is REAL data, reduced to one pose a second:

  t            (N,)      time of each pose, seconds from the first one (every fifth row of the 5 Hz odometry file)
  Z            (N-1, 3)  odometry from pose k to pose k + 1: forward, left [m], turn [rad] (five 5 Hz rows composed)
  gt_xy        (N, 2)    ground truth position at t: north, east [m] in the dataset's local frame
  gt_heading   (N,)      ground truth heading at t [rad], unwrapped
  fix_ok       (N,)      True where a consumer GPS fix lies within half a second of the pose, the fixes' stamps moved
                         1.1 s earlier (the lag the video measures)
  fix_xy       (N, 2)    that fix, north, east [m] (the dataset paper's linearisation); the nearest fix where fix_ok is False
  fix_ok_stamped, fix_xy_stamped    the same with the stamps as they are in the file
  fix_err_all  (22041,)  error of every 3-D consumer fix of the file against ground truth at its own stamp [m]
  fix_err_all_shifted    the same with the stamps moved 1.1 s earlier
  example_fix_deg  (2,)  one fix ten minutes in: latitude, longitude [deg]
  example_fix_gt   (2,)  ground truth at that fix's stamp: north, east [m]

    python make_gps_odometry_12.py <youtube-creator>/videos        (numpy, scipy; NCLT where go_facts.py expects it)
"""
import sys
from pathlib import Path

import numpy as np

VIDEOS = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(VIDEOS / "gps_odometry" / "proto"))
import go_facts as GO  # noqa: E402

d, nd = GO.data(), GO.nodes()
cg = d.gps
ok0, z0 = GO.match(cg, 0.0)
ok, z = GO.match(cg, 1.1)
k = int(np.argmin(np.abs(cg.t - (d.gt[0, 0] + 600e6))))
out = Path(__file__).resolve().parent / "gps_odometry_12.npz"
np.savez_compressed(
    out, t=(nd.t - nd.t[0]) * 1e-6, Z=nd.Z, gt_xy=nd.pg, gt_heading=nd.hg, fix_ok=ok, fix_xy=z, fix_ok_stamped=ok0, fix_xy_stamped=z0,
    fix_err_all=np.linalg.norm(cg.p - GO.gt_at(cg.t), axis=1), fix_err_all_shifted=np.linalg.norm(cg.p - GO.gt_at(cg.t - 1.1e6), axis=1),
    example_fix_deg=np.degrees([cg.lat[k], cg.lon[k]]), example_fix_gt=GO.gt_at(cg.t[k:k + 1])[0])
print(out, out.stat().st_size, "bytes;", nd.N, "poses,", int(ok.sum()), "fixes")

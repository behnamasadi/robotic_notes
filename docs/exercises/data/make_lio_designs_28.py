#!/usr/bin/env python3
"""Makes lio_designs_28.npz for 28_lio_designs_exercises.ipynb. The notebook only needs the .npz (and the
dataset's ground-truth file, see below).

REAL DATA, derived: the estimates of the clean benchmark run of video 28 (robotic_notes/lio_benchmark on
Newer College 2021, collection 1, "stairs"; eval_results/ncd_stairs_run1_clean, 2026-11-27), as kept in
youtube-creator, videos/lio_designs/proto/data:

  dlio, fast_lio, kiss_icp, kiss_icp_range100, lio_sam
        one row per pose the estimator published: stamp [s], x y z [m], qx qy qz qw (TUM order).
        kiss_icp is the run with max_range 20 m (voxel 0.2 m), kiss_icp_range100 the default (voxel 1 m).
        DLIO's 892 placeholder poses stamped 0 (published before its first IMU message) are left out.
  time_fast_lio_ms, time_dlio_ms            time per scan from the program's own log [ms]
  time_kiss_icp_ms, time_kiss_icp_range100_ms, time_lio_sam_ms
                                            scan in -> pose out, measured from outside [ms]
  bag_start                                 stamp of the recording's first message [s]

The ground truth is NOT in the file. It is the dataset's own gt-nc-stairs.csv (CC BY-NC-SA 4.0), which this
repo does not redistribute; the notebook reads it from disk or fetches it from the dataset's page.

    python make_lio_designs_28.py <youtube-creator>/videos        (numpy only)
"""
import sys
from pathlib import Path
import numpy as np

SRC = Path(sys.argv[1]).resolve() / "lio_designs" / "proto" / "data"
out = {}
for name in ("dlio", "fast_lio", "kiss_icp", "kiss_icp_range100", "lio_sam"):
    e = np.loadtxt(SRC / f"{name}.tum.gz")
    out[name] = e[e[:, 0] > 1e9]                       # drops DLIO's zero-stamped placeholders
assert len(np.loadtxt(SRC / "dlio.tum.gz")) - len(out["dlio"]) == 892
tm = np.load(SRC / "clean_timing.npz")
out["time_fast_lio_ms"] = 1000 * tm["fast_lio_own_s"]
out["time_dlio_ms"] = tm["dlio_own_ms"]
for name in ("kiss_icp", "kiss_icp_range100", "lio_sam"):
    out[f"time_{name}_ms"] = 1000 * tm[f"{name}_probe_s"]
out["bag_start"] = np.array(1625132455.0025844)
dst = Path(__file__).resolve().parent / "lio_designs_28.npz"
np.savez_compressed(dst, **out)
print(dst, f"{dst.stat().st_size / 1e3:.0f} kB", {k: v.shape for k, v in out.items()})

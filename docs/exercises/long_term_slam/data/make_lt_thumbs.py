"""Write lt_thumbs.npz (next to this file) with the functions and constants of the prototype of the lt_appearance_change
video (la_facts.py): same resize, frame selection and place truth as la_facts.facts(). Needs the EuRoC images of
MH_01_easy, its dark and harsh copies and MH_03_medium (paths: la_facts.ASL and la_facts.GT_MAV0).

    uv run --with numpy --with scipy --with opencv-python-headless python make_lt_thumbs.py [path/to/lt_appearance_change/proto]
"""
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
proto = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "workspace/youtube-creator/videos/lt_appearance_change/proto"
sys.path.insert(0, str(proto))
import la_facts as la  # noqa: E402


def stamps(names, idx):
    return np.array([int(names[i][:-4]) for i in idx], np.int64)


def place_truth(p, R, val, p_db, R_db, val_db):
    ok = (np.linalg.norm(p[:, None] - p_db[None], axis=2) < la.POSE_M) & (la.rot_deg(R, R_db) < la.POSE_DEG)
    return ok & val[:, None] & val_db[None]


with tempfile.TemporaryDirectory() as tmp:
    la.CACHE = Path(tmp)          # recompute the thumbnails from the images; leave the prototype's cache alone
    names = la.frames("MH_01", "easy")[1]
    names3 = la.frames("MH_03_medium")[1]
    db = np.arange(0, len(names), la.DB_STEP)
    q = np.arange(la.Q_OFF, len(names), la.Q_STEP)
    q3 = np.arange(la.Q_OFF, len(names3), la.Q_STEP)
    p, R, val, _ = la.gt_at(la.GT_MAV0, stamps(names, np.arange(len(names))))
    p3, R3, val3, _ = la.gt_at(la.ASL / "MH_03_medium/mav0", stamps(names3, q3))
    d = dict(db=la.thumbs("MH_01", "easy", db), db_frame=db,
             q_easy=la.thumbs("MH_01", "easy", q), q_dark=la.thumbs("MH_01", "dark", q), q_harsh=la.thumbs("MH_01", "harsh", q),
             q_frame=q, q_eval=q % la.DB_STEP != 0,
             same_place=place_truth(p[q], R[q], val[q], p[db], R[db], val[db]),
             q3=la.thumbs("MH_03_medium", None, q3), same_place3=place_truth(p3, R3, val3, p[db], R[db], val[db]))

out = Path(__file__).resolve().parent / "lt_thumbs.npz"
np.savez_compressed(out, **d)
for k, v in d.items():
    print(f"  {k:12s} {v.shape} {v.dtype}")
print(f"evaluated {int(d['q_eval'].sum())}; MH_03 queries with a true match {int(d['same_place3'].any(1).sum())}")
print(f"wrote {out}  ({out.stat().st_size / 2**20:.2f} MiB)")

"""Write lt_matches.npz (next to this file) from the prototype of the lt_dynamic_objects video. ld_facts.facts() is run
as it is; its local arrays for the clean static set are read off when it returns, so nothing of it is re-implemented.

    uv run --with numpy --with scipy --with opencv-python-headless python make_lt_matches.py [path/to/lt_dynamic_objects/proto]
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
proto = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "workspace/youtube-creator/videos/lt_dynamic_objects/proto"
sys.path.insert(0, str(proto))
import ld_facts as ld  # noqa: E402

code, L = ld.facts.__wrapped__.__code__, {}


def grab(frame, event, arg):
    if event == "return" and frame.f_code is code:
        L.update(frame.f_locals)


sys.setprofile(grab)
try:
    F = ld.facts.__wrapped__()
finally:
    sys.setprofile(None)

d = dict(p1=L["uS_A"], p2=L["uS_B"], X1=L["XS"], K=L["K"], R=L["T"][:3, :3], t=L["T"][:3, 3], sigma=L["sS"])
d = {k: np.asarray(v, np.float64) for k, v in d.items()}
assert all(np.isfinite(v).all() for v in d.values()) and len(d["p1"]) == F["matches_correct"]
out = Path(__file__).resolve().parent / "lt_matches.npz"
np.savez_compressed(out, **d)
print(f"{len(d['p1'])} matches; wrote {out}  ({out.stat().st_size / 1024:.0f} KiB)")
for k in ("epi_Fref_correct_median_px", "epi_Fref_correct_p95_px", "epi_Fref_correct_beyond_1dof_sigma1_pct",
          "false_alarm_epi_pct", "false_alarm_reproj_pct", "detect_epi_pct", "detect_reproj_pct",
          "pose_l2_breaks_at_pct", "pose_huber_breaks_at_pct", "pose_ransac_breaks_at_pct"):
    print(f"  {k}: {F[k]}")

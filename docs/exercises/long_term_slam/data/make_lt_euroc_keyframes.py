"""Write lt_euroc_keyframes.npz (next to this file) from the prototype of the lt_reduced_pose_graph video.
lr_facts.real_part() is run as it is; its keyframes and yaws are read off when it returns, so nothing is re-implemented.

    uv run --with numpy --with scipy python make_lt_euroc_keyframes.py [path/to/lt_reduced_pose_graph/proto]
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
proto = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "workspace/youtube-creator/videos/lt_reduced_pose_graph/proto"
sys.path.insert(0, str(proto))
import lr_facts as lr  # noqa: E402

L = {}


def grab(frame, event, arg):
    if event == "return" and frame.f_code is lr.real_part.__code__:
        L.update(frame.f_locals)


sys.setprofile(grab)
try:
    F = lr.real_part()
finally:
    sys.setprofile(None)

d = {s["name"]: np.c_[s["p"][s["kf"]], s["yaw"]].astype(np.float64) for s in L["sess"]}
assert list(d) == ["MH_01", "MH_03", "MH_04", "MH_05"], "a flight's ground truth is missing"
assert all(np.isfinite(v).all() for v in d.values())
out = Path(__file__).resolve().parent / "lt_euroc_keyframes.npz"
np.savez_compressed(out, **d)
print(f"wrote {out}  ({out.stat().st_size / 1024:.0f} KiB)")
for k in ("real_full_nodes_cum", "real_reduced_0p25m_cum", "real_reduced_0p5m_cum", "real_reduced_1m_cum", "real_overlap_with_earlier_pct"):
    print(f"  {k}: {F[k]}")

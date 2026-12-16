"""Write vs_pair.npz (next to this file) from the prototype of the vslam_taxonomy video, so the exercise
notebooks use the same pictures, depth, matches and reference pose as the video.

    uv run --with numpy --with opencv-python-headless python make_vs_pair.py [path/to/vslam_taxonomy/proto]
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
proto = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "workspace/youtube-creator/videos/vslam_taxonomy/proto"
sys.path.insert(0, str(proto))
import vt_facts as vt  # noqa: E402

K = vt.rig()["K"]
IA = vt.load(vt.IDX_A)
Z, _ = vt.stereo_depth(vt.IDX_A)
k, ref, _ = vt.choose_gap(IA, Z, K)
assert k == 4, k
IB = vt.load(vt.IDX_A + k)
uA, uB, _ = vt.orb_matches(IA, IB, vt.spread(vt.fast(IA), IA.shape))
z = Z[np.round(uA[:, 1]).astype(int), np.round(uA[:, 0]).astype(int)]
XA = vt.backproject(uA[:, 0], uA[:, 1], z.astype(float), K)
XA[~np.isfinite(z)] = np.nan
T = ref["T_ref"]

for I in (IA, IB):
    assert np.array_equal(I, I.astype(np.uint8)), "pictures are not integer valued"
out = Path(__file__).resolve().parent / "vs_pair.npz"
np.savez_compressed(out, IA=IA.astype(np.uint8), IB=IB.astype(np.uint8), depth=Z.astype(np.float32),
                    K=K, R=T[:3, :3], t=T[:3, 3], uA=uA, uB=uB, XA=XA)

has = np.isfinite(XA).all(1)
d = np.linalg.norm(vt.project(T, XA[has], K)[0] - uB[has], axis=1)
ok = d < vt.AGREE_PX
print(f"matches {len(uA)}, with depth {has.sum()}, within 2 px {ok.sum()}, RMS {np.sqrt((d[ok] ** 2).mean()):.3f} px")
print(f"wrote {out}  ({out.stat().st_size / 1024:.0f} KiB)")

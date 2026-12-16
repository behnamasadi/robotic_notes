"""Write vs_indirect.npz (next to this file) from the prototype of the vslam_indirect video: same pictures, ORB
keypoints and descriptors, stereo depths, reference pose and constant-velocity prediction as vi_facts.facts().

    uv run --with numpy --with opencv-python-headless python make_vs_indirect.py [path/to/vslam_indirect/proto]
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
proto = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "workspace/youtube-creator/videos/vslam_indirect/proto"
sys.path.insert(0, str(proto))
import vi_facts as vi  # noqa: E402
import cv2  # noqa: E402

cv2.setRNGSeed(vi.SEED)
E = vi.Data()
a = vi.IDX_A
A = E.img(a)
rays = lambda p: np.c_[(p - E.K[:2, 2]) / [E.K[0, 0], E.K[1, 1]], np.ones(len(p))]

g = cv2.goodFeaturesToTrack(A, 1500, 0.005, 8).reshape(-1, 2)
zg, _ = vi.stereo_depth(A, E.img(a, 1), g, E.fb)
gptsA = g[np.isfinite(zg)]
gXA = rays(gptsA) * zg[np.isfinite(zg), None]

kA, desA, pA = vi.detect(A)
zA, _ = vi.stereo_depth(A, E.img(a, 1), pA, E.fb)
XA = rays(pA) * zA[:, None]

motion = {k: vi.median_motion(E, E.T_gt(a + k), gptsA, gXA)[0] for k in vi.K_TRY}
k = min(motion, key=lambda q: abs(motion[q] - vi.MOTION_WANT))
kB, desB, pB = vi.detect(E.img(a + k))
T_ref = vi.refine(E, a + k, gptsA, gXA)[0]
T_pred = np.linalg.inv(vi.refine(E, a - k, gptsA, gXA)[0])      # the last interval once more, as in facts()

fast = cv2.FastFeatureDetector_create(vi.FAST_T, True).detect(A)
out = Path(__file__).resolve().parent / "vs_indirect.npz"
np.savez_compressed(out, K=E.K, R=T_ref[:3, :3], t=T_ref[:3, 3], R_pred=T_pred[:3, :3], t_pred=T_pred[:3, 3],
                    fastA=np.array([q.pt for q in fast]), kpA=pA, kpB=pB,
                    octA=np.array([q.octave for q in kA], np.uint8), octB=np.array([q.octave for q in kB], np.uint8),
                    desA=desA, desB=desB, XA=XA)
print(f"frame gap {k}; FAST {len(fast)}; ORB {len(pA)}/{len(pB)}; with depth {int(np.isfinite(zA).sum())}")
print(f"wrote {out}  ({out.stat().st_size / 1024:.0f} KiB)")

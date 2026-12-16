#!/usr/bin/env python3
"""Makes vins_fusion_24a.npz for 24a_vins_fusion_exercises.ipynb. The notebook only needs the .npz.

Everything in the file is SIMULATED. It comes from the rig of video 24a (youtube-creator,
videos/vins_fusion/proto and videos/okvis_anatomy/proto) and its cached runs:

  loop_t, vio_p, vio_R   the outdoor loop: time [s] and pose of each of the 999 VIO outputs, in the VIO's own
                         frame (first pose at the origin, heading zero). The poses the video's GPS graph reads.
  obs_frame, obs_lid     the round room, 60 s, one row per (image, wall point seen): image index (20 Hz) and point id
  obs_uv, obs_clean      the pixel the video's tracker got (0.5 px of noise) and the same pixel without noise
  obs_vel                the exact image velocity of that pixel [px/s]
  stamp                  the time of each image [s]

    python make_vins_fusion_24a.py <youtube-creator>/videos        (numpy and scipy; needs the cached loop run)
"""
import math, pickle, sys
from pathlib import Path
import numpy as np

VIDEOS = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(VIDEOS / "vins_fusion" / "proto"))
import vu_rig as U

V = U.V
OV, M = V.OV, V.M
run = next((VIDEOS / "okvis_anatomy/proto/__pycache__/vw_runs").glob("vu_loop_okvis_stereo_*.pkl"))
o = pickle.loads(run.read_bytes())
world = U.make_loop_world(T=U.LAP_S)
ks = o["frame_k"]
R0, p0 = world["R"][ks[0]], world["p"][ks[0]]
yaw0 = math.atan2(R0[1, 0], R0[0, 0])
Rz = V.Exp(np.array([0, 0, yaw0]))
vio_p = (o["est_p"] - p0) @ Rz
vio_R = np.einsum("ji,njk->nik", Rz, o["est_R"])
assert np.allclose(world["t"][ks], ks * V.DT)

w = V.World(T=60.0)
room = V.make_world(w)
frames = V.make_frames(room, w, seed=w.frame_seed)
tracks = V.make_tracks(room, w, frames, vel_mode="true")
fi, lid, uv, clean, vel = [], [], [], [], []
for i, (fr, tr) in enumerate(zip(frames, tracks)):
    ids = tr["lid"]
    L = OV._landmarks_at(room, w, room["t"][fr["k"]])[ids]
    pc = (L - room["p"][fr["k"]]) @ room["R"][fr["k"]] @ OV.R_CB_NOM.T
    fi.append(np.full(len(ids), i)); lid.append(ids); uv.append(fr["uv"][ids])
    clean.append(M.F_PX * pc[:, :2] / pc[:, 2:3]); vel.append(tr["vel"])
out = Path(__file__).with_name("vins_fusion_24a.npz")
np.savez_compressed(out, loop_t=ks * V.DT, vio_p=vio_p, vio_R=vio_R,
                    obs_frame=np.concatenate(fi).astype(np.int32), obs_lid=np.concatenate(lid).astype(np.int32),
                    obs_uv=np.concatenate(uv).astype(np.float32), obs_clean=np.concatenate(clean).astype(np.float32),
                    obs_vel=np.concatenate(vel).astype(np.float32),
                    stamp=np.array([fr["stamp"] for fr in frames]))
print(out, out.stat().st_size, "bytes;", len(np.concatenate(fi)), "pixel observations in", len(frames), "images")

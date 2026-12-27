#!/usr/bin/env python3
"""Makes cg_euroc_1300.npz for the camera-geometry exercise notebooks (cg/). The notebooks only need the .npz.

Everything in the file is REAL data, from EuRoC MH_01_easy (Burri et al., IJRR 2016), as the rig of the
camera-geometry videos uses it (youtube-creator, videos/camera_projection/proto/cg_rig.py):

  kp0_1300, kp1_1300   raw (distorted) pixel positions of the features found in cam0 and cam1 at image 1300
  s_1300               the cam0/cam1 matches at image 1300: rows (index into kp0_1300, index into kp1_1300)
  kp0_1310             raw pixel positions of the features found in cam0 at image 1310, half a second later
  m_1300_1310          the cam0 matches from image 1300 to image 1310: rows (index into kp0_1300, index into kp0_1310)
  T_WC0_1300, T_WC0_1310   the pose of cam0 in the world at the two images, 4x4: the dataset's ground-truth body
                       pose at the nearest 200 Hz sample, composed with the camera's mount
  ba_R, ba_t           the pose (world -> camera, world = cam0 at image 1300) of image 1310 that the video on the
                       reprojection Jacobian starts from: P3P with RANSAC, then Gauss-Newton, on the stereo points
  ba_X, ba_uv          the one observation that video works through: the point [m] and its measured, undistorted pixel

    python make_cg_euroc_1300.py <youtube-creator>/videos        (numpy only)
"""
import sys
from pathlib import Path

import numpy as np

VIDEOS = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(VIDEOS / "camera_projection" / "proto"))
import cg_rig as C

M = C.euroc_matches()
T = C.euroc_cam_poses(M["stamps"][[1300, 1310]])
ba, info = C.euroc_ba_problem()
c = 2                                            # camera 2 of that problem is image 1310
k = int(np.flatnonzero(ba.cam == c)[0])
out = Path(__file__).resolve().parent / "cg_euroc_1300.npz"
np.savez_compressed(out, kp0_1300=M["kp0_1300"], kp1_1300=M["kp1_1300"], s_1300=M["s_1300"], kp0_1310=M["kp0_1310"],
                    m_1300_1310=M["m_1300_1310"], T_WC0_1300=T[0], T_WC0_1310=T[1],
                    ba_R=ba.Rs[c], ba_t=ba.ts[c], ba_X=ba.X[int(ba.pt[k])], ba_uv=ba.uv[k])
print(out, out.stat().st_size, "bytes")

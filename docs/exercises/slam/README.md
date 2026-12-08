# Exercises for the standalone SLAM-systems videos

One notebook per video. Every number in a solution is printed by code in the notebook; every number the video says
comes from here. Data: synthetic, made in each notebook's setup cell with a fixed seed, plus real EuRoC MH_01 `cam0`
images (videos 1 and 2) and the standard Intel, M3500 and sphere pose graphs (video 1); each question says which.

* **1** follows the IMU-series format: 42 questions in the video's order, tagged, with starter code for the `[code]`
  questions, analytic-against-sampled uncertainty checks, and small from-scratch numpy versions of FAST-9, the
  intensity-centroid angle, steered BRIEF and Hamming matching, the 8-point essential matrix with RANSAC, DLT
  triangulation with COLMAP's checks, a local bundle adjustment (with the Schur complement), a k-majority vocabulary
  with tf-idf and VLAD, PCM with a maximum clique, GNC with Geman–McClure, a sparse 2D pose-graph solver (batch and
  incremental), chordal rotation averaging and positions from directions, ending in a back end on top of a tracker.
* **2** follows the IMU-series format (see [../README.md](../README.md)): 40 questions in the video's order, tagged, with
  starter code for the `[code]` questions, analytic-against-sampled uncertainty checks, and small from-scratch numpy
  versions of Lucas–Kanade, direct SE(3) alignment, LSD-style tracking, a mini-DSO, a mini-SVO with its depth filter,
  dense-flow tracking and an IMU bridge, ending in a switching front end.
* **3** follows the same format: 41 questions in the video's order, tagged, with starter code for the `[code]` questions,
  a linearised-against-sampled pre-integration noise check, and **a small DM-VIO from scratch** in a 1-D world (a camera
  sliding along a textured wall, 1-D images, a 1-D accelerometer; true scale 1.2 against a first guess of 1.0): DSO's
  photometric residual with gain, offset, Huber and the 8-pixel pattern, a Gauss–Newton window with the Schur
  complement, pre-integration with its bias Jacobians, the IMU factor through the scale, marginalisation into a prior,
  FEJ in the scale direction, the scale-held / scale-in-prior / batch windows, the delayed graph with readvancing, the
  coarse and pose-graph-BA IMU initialisers, the dynamic photometric weight, and the failure cases (rolling shutter,
  vignetting, image sizes), ending in the whole small DM-VIO on a run with a ghosted frame.

| # | Video | Questions | Notebook |
|---|---|---|---|
| 1 | ORB-SLAM3, Rebuilt with Today's Parts | 42 | [01_modern_orbslam_exercises.ipynb](01_modern_orbslam_exercises.ipynb) |
| 2 | When the Wall Has No Texture — Direct, Semi-Direct, Dense, and the IMU | 40 | [02_low_texture_tracking_exercises.ipynb](02_low_texture_tracking_exercises.ipynb) |
| 3 | DM-VIO — Direct Visual-Inertial Odometry with Delayed Marginalization | 41 | [03_dm_vio_exercises.ipynb](03_dm_vio_exercises.ipynb) |

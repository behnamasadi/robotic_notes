# Exercises: how to evaluate maps, trajectories, loop closure and photogrammetry

One notebook, not tied to a video: the metrics people use to score a SLAM, mapping or photogrammetry result, and how
each one misleads when it is used carelessly. Every number in a solution is printed by code in the notebook. Data:
synthetic only, made in the setup cell with fixed seeds (a phone walk twice around an office corridor loop with a
drifting visual-inertial estimate, a KITTI-like 1.5 km drive with traffic-light stops, a room as a reference laser scan
and as a handheld reconstruction with a gap, a doubled wall and floaters, a drone survey with ground control and
check points, a test image and ray-cast depth maps). numpy, scipy, matplotlib and OpenCV; it runs top to bottom in
about 15 s.

* **1** follows the IMU-series format (see [../README.md](../README.md)): 49 questions, tagged, with starter code
  (signature, docstring, `# TODO`) for the `[code]` questions, a folded solution and a solution cell under each. Each
  metric gets its definition, a derivation or proof where one exists (Umeyama/Horn with the reflection fix, RPE's
  invariance, NEES's chi-square bounds, recall at 100 % precision, the mean distance to a sampled reference, the
  chi-square of reprojection errors, the NSSDA factors 1.7308 and 1.9600, PSNR from MSE), a numeric example by hand, a
  from-scratch implementation, and a scenario where it gives the wrong answer unless used right. Sections:
  trajectories (ATE with SE(3)/Sim(3), alignment direction and subset, RPE per frame and per distance, scale drift,
  coverage, timestamps and clock offsets, NEES/ANEES); loop closure (GT labels from poses and overlap, PR curve and AP,
  recall@N, R@100P, a pose graph with one false loop, robust kernels, loop pose error); maps (C2C, cloud-to-surface,
  Chamfer, Hausdorff, precision/recall/F-score at τ, density, the reference's noise, map-fitted alignment, M3C2, doubled
  walls); photogrammetry (reprojection error, track length and registered images, GSD, scale bars, GCP vs check-point
  RMSE, NSSDA); rendering and depth (PSNR, SSIM, exposure, AbsRel/RMSE/δ); statistics (heavy tails, bootstrap
  intervals, paired comparisons). It ends in a mini-project: the full evaluation table of three back ends on the phone
  walk, and which single numbers would have picked the wrong winner.

| # | Topic | Questions | Notebook |
|---|---|---|---|
| 1 | Evaluation metrics: trajectories, loop closure, point clouds, photogrammetry, rendering, statistics | 49 | [01_evaluation_metrics_exercises.ipynb](01_evaluation_metrics_exercises.ipynb) |

# Exercises: factor graphs for SLAM

Try each question before opening its solution. Run a notebook from this folder, top to bottom.

```
uv venv --python 3.11 && uv pip install gtsam==4.2.2 "numpy<2" scipy matplotlib jupyter
```

## GTSAM practice (you write the GTSAM calls)

Start here to learn GTSAM: small problems first, then real LiDAR, IMU and camera data. Read 15, 16 and 17 first for GTSAM's types, noise models, custom factors and pre-integration.

| # | Topic | Questions | Notebook |
|---|---|---|---|
| 19 | GTSAM: elimination, ordering and the Bayes tree (videos 7 to 9) | 8 | [19_gtsam_elimination_bayes_tree_exercises.ipynb](19_gtsam_elimination_bayes_tree_exercises.ipynb) |
| 20 | GTSAM: iSAM2 in practice (video 10) | 10 | [20_gtsam_isam2_exercises.ipynb](20_gtsam_isam2_exercises.ipynb) |
| 21 | GTSAM: marginalization and fixed-lag smoothing (videos 6, 11 and 11b) | 7 | [21_gtsam_marginalization_fixed_lag_exercises.ipynb](21_gtsam_marginalization_fixed_lag_exercises.ipynb) |
| 22 | GTSAM: LiDAR SLAM on a real staircase | 8 | [22_gtsam_lidar_slam_exercises.ipynb](22_gtsam_lidar_slam_exercises.ipynb) |
| 23 | GTSAM: LiDAR-inertial odometry on a real staircase | 9 | [23_gtsam_lidar_inertial_exercises.ipynb](23_gtsam_lidar_inertial_exercises.ipynb) |
| 24 | GTSAM: stereo visual-inertial odometry on EuRoC MH_01 | 9 | [24_gtsam_vio_exercises.ipynb](24_gtsam_vio_exercises.ipynb) |

19 to 21 use the Intel Research Lab pose graph. 22 and 23 use the Newer College 2021 "stairs" recording (registrations in `../data/lidar_stairs_22.npz`, CC BY-NC-SA 4.0; ground truth is downloaded on first run).
24 uses EuRoC MH_01 (tracks in `../data/vio_euroc_24.npz`, IMU and ground truth from `data/euroc`).

## One notebook per video (01 to 18)

Mostly numpy from scratch; 15 to 17 use GTSAM.

| # | Topic | Questions | Notebook |
|---|---|---|---|
| 1 | Pose-Graph SLAM: Odometry, a Loop Closure, and One Measurement Residual | 8 | [01_pose_graph_slam_exercises.ipynb](01_pose_graph_slam_exercises.ipynb) |
| 2 | What a Factor Graph Is: Variables, Factors, and MAP as Least Squares | 8 | [02_factor_graph_intro_exercises.ipynb](02_factor_graph_intro_exercises.ipynb) |
| 3 | The Information Matrix: Linearising a Factor and Adding Its Four Blocks | 9 | [03_information_matrix_exercises.ipynb](03_information_matrix_exercises.ipynb) |
| 3b | Factor Graphs for SLAM: Sigma, Omega, Lambda and H in Graph SLAM, and the Jacobians A and B by Hand | 41 | [03b_pose_graph_jacobians_exercises.ipynb](03b_pose_graph_jacobians_exercises.ipynb) |
| 4 | Gauss–Newton and Levenberg–Marquardt on a Real Pose Graph | 7 | [04_factor_graph_gauss_newton_exercises.ipynb](04_factor_graph_gauss_newton_exercises.ipynb) |
| 5 | Landmark SLAM: A Factor Graph with Two Kinds of Variables | 9 | [05_landmark_slam_exercises.ipynb](05_landmark_slam_exercises.ipynb) |
| 6 | Marginalization and the Schur Complement | 8 | [06_factor_graph_marginalization_exercises.ipynb](06_factor_graph_marginalization_exercises.ipynb) |
| 7 | Variable Elimination: Solving the Graph One Variable at a Time | 8 | [07_factor_graph_elimination_exercises.ipynb](07_factor_graph_elimination_exercises.ipynb) |
| 8 | Elimination Ordering and Fill-in: Why the Order Decides the Cost | 8 | [08_elimination_ordering_exercises.ipynb](08_elimination_ordering_exercises.ipynb) |
| 9 | The Bayes Tree: Cliques, Frontal Variables and Separators | 8 | [09_bayes_tree_exercises.ipynb](09_bayes_tree_exercises.ipynb) |
| 10 | iSAM2: Updating the Solution When One Factor Arrives | 7 | [10_isam2_exercises.ipynb](10_isam2_exercises.ipynb) |
| 11 | Fixed-Lag Smoothing: Keeping a Window and Marginalizing the Rest | 8 | [11_fixed_lag_smoothing_exercises.ipynb](11_fixed_lag_smoothing_exercises.ipynb) |
| 11b | Factor Graphs for SLAM: Marginalization in Practice: What to Remove, When, and Whether It Can Come Back | 40 | [11b_marginalization_in_practice_exercises.ipynb](11b_marginalization_in_practice_exercises.ipynb) |
| 12 | GPS and Odometry on a Real Robot: A Factor on One Pose | 8 | [12_gps_odometry_exercises.ipynb](12_gps_odometry_exercises.ipynb) |
| 13 | Robust Factors: What One Wrong Measurement Does | 8 | [13_robust_factors_exercises.ipynb](13_robust_factors_exercises.ipynb) |
| 14 | A Pose Graph in 3D: ⊕, ⊖, and Why the Starting Guess Matters | 8 | [14_pose_graph_se3_exercises.ipynb](14_pose_graph_se3_exercises.ipynb) |
| 15 | GTSAM in Practice: Values, Keys, Factors, Noise Models and the Optimizer | 9 | [15_gtsam_pose_graph_exercises.ipynb](15_gtsam_pose_graph_exercises.ipynb) |
| 16 | Writing Your Own Factor in GTSAM, and Checking Its Jacobian | 8 | [16_gtsam_custom_factor_exercises.ipynb](16_gtsam_custom_factor_exercises.ipynb) |
| 17 | An IMU and GPS in GTSAM: ImuFactor, GPSFactor and iSAM2 | 9 | [17_gtsam_imu_gps_exercises.ipynb](17_gtsam_imu_gps_exercises.ipynb) |
| 18 | A Filter vs a Smoother on One Flight: ESKF vs Factor Graph on EuRoC | 7 | [18_filter_vs_smoother_exercises.ipynb](18_filter_vs_smoother_exercises.ipynb) |

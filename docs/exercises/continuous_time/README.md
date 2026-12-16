# Exercises for the continuous-time series

One notebook per video of the series *a trajectory as a Gaussian process, from white noise to poses* (11 videos).
Watch the video, then work through its notebook. Each has 25 or more questions: calculations by hand, derivations and
proofs, code to write, and "what if" questions where you predict before you run. A mini-project closes each one.

**Try each question before opening its solution.** Solutions are folded under *Solution*; every number in them is
printed by code in the notebook, not typed.

**Notation** is Barfoot's, *State Estimation for Robotics* (equation numbers are those of the author's free PDF,
first-edition numbering), with the SLAM Handbook, ch. 2, as the second source. From notebook 10 on, a pose
perturbation multiplies on the **left**, $\mathbf T = \exp(\boldsymbol\xi^\wedge)\check{\mathbf T}$, and a pose maps
world coordinates to the robot's frame: this differs from the Lie-series notebooks in [`../lie/`](../lie/README.md),
which use right-⊕.

| # | Notebook | Video |
|---|---|---|
| 1 | [`01_gp_trajectory_prior_exercises.ipynb`](01_gp_trajectory_prior_exercises.ipynb) | A Trajectory as a Gaussian Process — the Random-Walk Prior and Its Covariance Function |
| 2 | [`02_gp_regression_exercises.ipynb`](02_gp_regression_exercises.ipynb) | Gaussian Process Regression — Estimating a Trajectory from Noisy Measurements at Any Times |
| 3 | [`03_gp_information_form_exercises.ipynb`](03_gp_information_form_exercises.ipynb) | From the Conditional to Least Squares — the Information Form of Gaussian Process Regression |
| 4 | [`04_gp_sde_prior_exercises.ipynb`](04_gp_sde_prior_exercises.ipynb) | From a Differential Equation to a Prior — the Transition Function, the Mean and the Covariance of a Linear Model |
| 5 | [`05_gp_sparse_prior_exercises.ipynb`](05_gp_sparse_prior_exercises.ipynb) | Why the Inverse Kernel Matrix Is Tridiagonal — the Sparse Prior and Its Factor Graph |
| 6 | [`06_gp_interpolation_exercises.ipynb`](06_gp_interpolation_exercises.ipynb) | Asking for the State at Any Time — Interpolation from Two Neighbours |
| 7 | [`07_gp_constant_velocity_exercises.ipynb`](07_gp_constant_velocity_exercises.ipynb) | The Constant-Velocity Prior — a Cubic Between Two States, on Real Data |
| 8 | [`08_gp_batch_equivalence_exercises.ipynb`](08_gp_batch_equivalence_exercises.ipynb) | The Whole Estimator in One Pass — a Filter, a Smoother and the Batch Solution |
| 9 | [`09_gp_nonlinear_exercises.ipynb`](09_gp_nonlinear_exercises.ipynb) | When the Models Are Not Linear — Linearise, Solve, Repeat |
| 10 | [`10_gp_se3_prior_exercises.ipynb`](10_gp_se3_prior_exercises.ipynb) | A Motion Prior for Poses — Constant Velocity on SE(3) |
| 11 | [`11_gp_steam_exercises.ipynb`](11_gp_steam_exercises.ipynb) | Trajectory Estimation and Mapping in Continuous Time — and How Splines Compare |

**Code.** numpy and matplotlib only. [`ct_tools.py`](ct_tools.py), next to the notebooks, holds the few helpers they
share from notebook 3 on (the `check` printer, the Leica loader, the constant-velocity `Φ` and `Q_k`, a matrix
exponential). Notebooks 1 and 2 are self-contained. The questions ask you to write the important pieces yourself first.

**Data.** Notebooks 1–3, 5, 7 and 8 use the Leica positions of EuRoC MH_01_easy (`mav0/leica0/data.csv`), loaded the same
way as the IMU-series exercises: download MH_01_easy in the ASL format from the dataset page,
<https://ethz-asl.github.io/datasets/euroc-mav/>, unzip it under `data/euroc/MH_01_easy/` at the repository root.
Notebooks 4, 6 and 9–11 use small or simulated examples, and say so wherever a simulated number appears.

**Check the format** of a notebook with `python3 ../check_exercises.py <notebook>`.

# Exercises for the long-term SLAM series

One notebook per video. Watch the video, then work through its notebook. Each has 25 questions: calculations by hand,
derivations and proofs, code to write, and "what if" questions where you predict before you run. A mini-project closes
each one.

**Try each question before opening its solution.** The explanation is folded under *Solution*; the solution code is in
a visible cell under it, with its output.

| # | Notebook | Video | Data |
|---|---|---|---|
| 1 | [`01_lt_reduced_pose_graph_exercises.ipynb`](01_lt_reduced_pose_graph_exercises.ipynb) | Long-term SLAM: a pose graph that stops growing (`lt_reduced_pose_graph`) | simulated routes; keyframe poses of four real EuRoC flights |
| 2 | [`02_lt_node_removal_exercises.ipynb`](02_lt_node_removal_exercises.ipynb) | Removing a node: fill-in, and the best tree in its place (`lt_node_removal`) | simulated only, no data file |
| 3 | [`03_lt_dynamic_objects_exercises.ipynb`](03_lt_dynamic_objects_exercises.ipynb) | Moving objects: the epipolar test and what it cannot see (`lt_dynamic_objects`) | matches between two real EuRoC MH_01 frames, with simulated moving objects on top |
| 4 | [`04_lt_persistence_filter_exercises.ipynb`](04_lt_persistence_filter_exercises.ipynb) | Is it still there? The persistence filter (`lt_persistence_filter`) | simulated only, no data file |
| 5 | [`05_lt_multi_session_exercises.ipynb`](05_lt_multi_session_exercises.ipynb) | Multi-session SLAM: anchor nodes (`lt_multi_session`) | simulated only, no data file |
| 6 | [`06_lt_appearance_change_exercises.ipynb`](06_lt_appearance_change_exercises.ipynb) | The same place at night: matching sequences, and keeping more than one appearance (`lt_appearance_change`) | thumbnails of two real EuRoC flights and of our own degraded copies of the first |
| 7 | [`07_lt_prior_map_exercises.ipynb`](07_lt_prior_map_exercises.ipynb) | Localising in an earlier map: the Schmidt–Kalman update (`lt_prior_map`) | simulated only, no data file |

**Running them.** The notebooks need numpy, scipy and matplotlib (scipy is used by 6 and 7). With uv, from this folder:

```
uv run --with numpy --with scipy --with matplotlib --with jupyterlab jupyter lab
```

Each runs from top to bottom in under a minute or so on a desktop.

**Code.** [`lt_tools.py`](lt_tools.py), next to the notebooks, holds the shared helpers:

- `check(name, got, want, tol)` prints the computed and the expected value and asserts that they agree.
- `rotvec(w)` turns a rotation vector into a 3 × 3 rotation matrix.
- `load_matches()` returns the matched pixels, 3D points, camera matrix, reference pose and per-match pixel noise for notebook 3.
- `load_euroc_keyframes()` returns the keyframe poses `(x, y, z, yaw)` of MH_01, MH_03, MH_04 and MH_05 for notebook 1.
- `load_thumbs()` returns the stored and query thumbnails and the place ground truth for notebook 6.

**Data.** All three files are included, so nothing has to be downloaded to work through the notebooks.

| File | What it holds | Real or not | Made by |
|---|---|---|---|
| `data/lt_euroc_keyframes.npz` | ground-truth keyframes (one every 0.25 m or 15°) of four machine-hall flights, in one frame | real (ground truth) | `data/make_lt_euroc_keyframes.py`, from the prototype of `lt_reduced_pose_graph` |
| `data/lt_matches.npz` | 494 ORB matches between MH_01 images 1300 and 1304 with stereo depth, and the refined reference pose | real; the moving objects of notebook 3 are simulated inside the notebook and are not in the file | `data/make_lt_matches.py`, from the prototype of `lt_dynamic_objects` |
| `data/lt_thumbs.npz` | 64 × 32 grey pictures: MH_01 every 5th frame (stored), MH_01 every 7th frame as `easy`, `dark` and `harsh` (queries), MH_03 every 7th frame, and which pairs are within 1 m and 20° | real, except `dark` and `harsh`: our own darkened, noisy, blurred copies of the real MH_01 images, not a second recording | `data/make_lt_thumbs.py`, from the prototype of `lt_appearance_change` |

The make scripts import the prototypes of the videos (`youtube-creator/videos/<slug>/proto/`) and need the EuRoC
machine-hall data at the paths those prototypes name; each takes the path of its `proto` folder as an optional argument:

```
uv run --with numpy --with scipy python data/make_lt_euroc_keyframes.py [path/to/lt_reduced_pose_graph/proto]
uv run --with numpy --with scipy --with opencv-python-headless python data/make_lt_matches.py [path/to/lt_dynamic_objects/proto]
uv run --with numpy --with scipy --with opencv-python-headless python data/make_lt_thumbs.py [path/to/lt_appearance_change/proto]
```

**Check the format** of a notebook with `python3 ../check_exercises.py <notebook>`.

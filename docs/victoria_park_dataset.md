# The Victoria Park dataset

[`data/slam/victoria_park.txt`](../data/slam/victoria_park.txt) (the file GTSAM ships) is a 2D SLAM
dataset from a vehicle driving about 4 km through Victoria Park in Sydney, with trees as landmarks.
It has 6,969 poses and 151 landmarks.

Each line is one measurement (one factor in the graph), not a position on a map. There are two types:

| Type | Lines | What it measures |
|---|---|---|
| `ODOMETRY` | 6,968 | how the vehicle moved between two poses |
| `LANDMARK` | 3,640 | where a tree is, as seen from a pose |

Poses and landmarks share one set of IDs (0 to 7119). In `LANDMARK 4 5 ...`, `5` is a tree, and there
is no pose 5.

For a worked solution, step by step, see [victoria_park_slam.ipynb](victoria_park_slam.ipynb).

## `ODOMETRY`

```
ODOMETRY 0 1 0.000985144 -3.63222e-10 -1.54136e-06 0.0001 0 0 4e-06 0 4e-06
```

| Column | Value | Meaning |
|---|---|---|
| 1 | `ODOMETRY` | measurement type |
| 2, 3 | `0 1` | from pose 0 to pose 1 |
| 4 | `0.000985` | dx: forward motion [m], here about 1 mm |
| 5 | `-3.6e-10` | dy: sideways motion [m], left is positive, here about 0 |
| 6 | `-1.5e-06` | dθ: heading change [rad], here about 0 |
| 7 to 12 | `0.0001 0 0 4e-06 0 4e-06` | covariance: xx, xy, xθ, yy, yθ, θθ |

The motion is expressed in the frame of the first pose (pose 0 here). On this line the vehicle is
practically standing still.

The covariance columns are the upper triangle of a symmetric 3×3 matrix, so the standard deviations
are:

- σx = √0.0001 = 1 cm
- σy = √0.000004 = 2 mm
- σθ = 0.002 rad ≈ 0.11°

## `LANDMARK`

```
LANDMARK    4      5     11.5387   -3.2007   0.4  0  0.4
column 1    2      3        4         5       6   7   8
          pose 4  tree 5     x         y
```

| Column | Value | Meaning |
|---|---|---|
| 1 | `LANDMARK` | measurement type |
| 2 | `4` | the pose the tree is seen from |
| 3 | `5` | the landmark (tree) ID |
| 4 | `11.5387` | x: how far ahead the tree is [m] |
| 5 | `-3.2007` | y: how far to the side [m], positive is left, negative is right |
| 6 to 8 | `0.4 0 0.4` | covariance: xx, xy, yy, so σ = √0.4 ≈ 0.63 m per axis |

So this tree is 11.54 m ahead of the vehicle and 3.20 m to its **right**:

```
                  ahead (+x)
                      ↑
                      |
                      |- - - - 🌳 tree 5     ↑
                      |  3.20 m              |
   left (+y) ←        |                      | 11.54 m
                      |                      |
                      🚗 pose 4              ↓
```

In a straight line it is √(11.54² + 3.20²) ≈ 11.97 m away, about 15.5° to the right of the heading.

### From the vehicle frame to the map

x and y are **not map coordinates**. If the vehicle turned around, the same tree would get different
values, although the tree never moved. To place it on the map you need the pose (px, py, θ):

```
map_x = px + cos θ · x − sin θ · y
map_y = py + sin θ · x + cos θ · y
```

## Noise and drift

Every line of one type has the same covariance. Odometry is precise per step, but its errors build up
over 4 km. Seeing the same tree again ties distant poses together and corrects that drift.

## Differences from a `.g2o` file

The [INTEL pose graph](../data/slam/input_INTEL_g2o.g2o) uses the [g2o format](g2o.md):

- it stores the **information matrix** (the inverse of the covariance), Victoria Park stores the
  covariance;
- it has poses only, Victoria Park has poses and landmarks.

## Loading it

`load_victoria_park()` in [`fg_tools.py`](exercises/fg/fg_tools.py) reads the file and numbers poses
and landmarks separately, each from 0. Run this from `docs/exercises/fg`:

```python
from fg_tools import load_victoria_park

vp = load_victoria_park()
print(vp["NP"], vp["NL"])   # 6969 151
```

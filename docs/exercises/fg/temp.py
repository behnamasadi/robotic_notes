import sys
from importlib.metadata import version
from pathlib import Path

import numpy as np
import gtsam
from gtsam.symbol_shorthand import L, X

sys.path.insert(0, str(Path.cwd()))          # fg_tools.py sits next to this notebook
from fg_tools import chi2, data_dir, load_g2o, measured_frame, res, rot2, video

np.set_printoptions(precision=4, suppress=True)
print("gtsam", version("gtsam"), "numpy", np.__version__)
assert version("gtsam").startswith("4.2"), "this notebook's numbers are those of gtsam 4.2.2: pip install gtsam==4.2.2"
INTEL = data_dir() / "input_INTEL_g2o.g2o"
Sigmas = gtsam.noiseModel.Diagonal.Sigmas
rms = lambda d: float(np.sqrt(np.mean(np.asarray(d) ** 2)))
############################################
import matplotlib.pyplot as plt
import numpy as np

odometry, sightings = [], []
for line in open(data_dir() / "victoria_park.txt"):
    p = line.split()
    if p[0] == "ODOMETRY":
        odometry.append((int(p[1]), int(p[2]), np.array(p[3:6], float)))    # i, j, (dx, dy, dtheta)
    else:
        sightings.append((int(p[1]), int(p[2]), np.array(p[3:5], float)))   # pose i, tree l, (x, y)

print(len(odometry), "odometry lines,", len(sightings), "sightings")


def T(x, y, theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1]])


w_T = {0: np.eye(3)}                      # pose 0 is the world frame
for i, j, z in odometry:
    w_T[j] = w_T[i] @ T(*z)               # w_T_j = w_T_i * i_T_j

print(len(w_T), "poses")
print(np.round(w_T[1000], 3))


path = np.array([w_T[k][:2, 2] for k in sorted(w_T)])
plt.figure(figsize=(7, 7))
plt.plot(*path.T, lw=0.8)
plt.plot(0, 0, "ko", label="pose 0")
plt.axis("equal")
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.title("Odometry only (dead reckoning)")
plt.legend()
plt.show()
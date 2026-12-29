# Victoria Park, step by step. Run from this folder, cell by cell (or all at once).
# %% Step 0: read the file
import numpy as np
from fg_tools import data_dir

odometry, sightings = [], []
for line in open(data_dir() / "victoria_park.txt"):
    p = line.split()
    if p[0] == "ODOMETRY":
        odometry.append((int(p[1]), int(p[2]), np.array(p[3:6], float)))      # i, j, (dx, dy, dtheta)
    else:
        sightings.append((int(p[1]), int(p[2]), np.array(p[3:5], float)))     # pose, tree, (x, y)


def R(theta):
    return np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])


# %% Step 1: chain the odometry to get every pose on the map (dead reckoning)
poses = {0: np.zeros(3)}                  # we choose the first pose as the origin
for i, j, (dx, dy, dth) in odometry:
    px, py, th = poses[i]
    poses[j] = np.r_[np.array([px, py]) + R(th) @ [dx, dy], th + dth]
print("poses:", len(poses), " last pose:", np.round(poses[j], 1))

# %% Step 2: place each tree where its FIRST sighting says it is
trees, first_seen = {}, {}
for i, l, z in sightings:
    if l not in trees:
        trees[l] = poses[i][:2] + R(poses[i][2]) @ z
        first_seen[l] = i
print("trees:", len(trees))


# %% Step 3: residual of a sighting = predicted - measured, both in the vehicle frame
def residual(i, l, z):
    predicted = R(poses[i][2]).T @ (trees[l] - poses[i][:2])
    return predicted - z


print("\nfirst sightings of tree 5:")
for i, l, z in [s for s in sightings if s[1] == 5][:5]:
    print(f"  pose {i:5d}  measured {np.round(z, 2)}  residual {np.round(residual(i, l, z), 2)}")

r = np.array([residual(*s) for s in sightings])
dist = np.linalg.norm(r, axis=1)
k = int(dist.argmax())
i, l, z = sightings[k]
print(f"\nmedian residual {np.median(dist):.2f} m, largest {dist[k]:.1f} m (tree {l}, pose {i}, first seen at pose {first_seen[l]})")
print(f"cost = sum of r^2 / 0.4 = {np.sum(r**2) / 0.4:.0f}")

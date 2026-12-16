"""Helpers for the long-term SLAM exercise notebooks. numpy only.

check(name, got, want, tol)
    Print "[ok] name: got   expected: want" (or "[MISMATCH] ...") and assert |got - want| <= tol, elementwise.

rotvec(w)   rotation vector (axis times angle, rad) -> 3x3 rotation matrix (Rodrigues)

load_matches() -> types.SimpleNamespace with
    p1, p2    (n, 2) float pixel positions (column u, row v) of the real ORB matches that the video's prototype calls
              correct (stereo depth available, within 3 px of the reference projection); EuRoC MH_01_easy, images 1300 and 1304
    X1        (n, 3) the matched points in camera 1's frame, metres, from the stereo depth at the first picture
    K         3x3 pinhole matrix of the rectified camera
    R, t      refined reference pose of camera 2 with respect to camera 1: X2 = R @ X1 + t
    sigma     (n,) pixel standard deviation of each match, 1.2**level, level = ORB pyramid level of the keypoint in picture 2
    Read from data/lt_matches.npz next to this file (made by data/make_lt_matches.py).

load_euroc_keyframes() -> list of four (N, 4) float arrays, one per EuRoC flight in the order MH_01, MH_03, MH_04, MH_05:
    rows (x, y, z, yaw), the ground-truth keyframes of the video's prototype (one every 0.25 m or 15 deg), metres in the
    hall's common frame, yaw = heading of the cam0 optical axis in radians.
    Read from data/lt_euroc_keyframes.npz next to this file (made by data/make_lt_euroc_keyframes.py).

load_thumbs() -> types.SimpleNamespace with 64 x 32 grey thumbnails (uint8, not normalised) of EuRoC machine-hall flights
    db          (737, 32, 64) stored pictures: MH_01_easy, every 5th frame;  db_frame (737,) their frame numbers
    q           dict "easy" / "dark" / "harsh" -> (526, 32, 64): every 7th frame of MH_01 from frame 3, as recorded and as
                the video's own degraded copies;  q_frame (526,) their frame numbers
    q_eval      (526,) bool, False where q_frame is a multiple of 5 (the very same image as a stored one)
    same_place  (526, 737) bool, ground-truth poses within 1 m and 20 deg (all False for a query without ground truth)
    q3, same_place3   the same for MH_03_medium, every 7th frame from 3: (n3, 32, 64) and (n3, 737)
    Read from data/lt_thumbs.npz next to this file (made by data/make_lt_thumbs.py).
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def check(name, got, want, tol):
    got_a, want_a = np.asarray(got, float), np.asarray(want, float)
    ok = bool(np.all(np.abs(got_a - want_a) <= tol))
    fmt = {"float_kind": lambda v: f"{v:.6g}"}
    show = lambda a: np.array2string(a, formatter=fmt, separator=", ")
    print(f"  [{'ok' if ok else 'MISMATCH'}] {name}: {show(got_a)}   expected: {show(want_a)}")
    assert ok, name


def rotvec(w):
    w = np.asarray(w, float)
    th = np.linalg.norm(w)
    if th < 1e-15:
        return np.eye(3)
    x, y, z = w / th
    S = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(th) * S + (1 - np.cos(th)) * S @ S


def load_matches():
    with np.load(Path(__file__).resolve().parent / "data" / "lt_matches.npz") as d:
        return SimpleNamespace(**{k: d[k].astype(float) for k in ("p1", "p2", "X1", "K", "R", "t", "sigma")})


def load_euroc_keyframes():
    with np.load(Path(__file__).resolve().parent / "data" / "lt_euroc_keyframes.npz") as d:
        return [d[k].astype(float) for k in ("MH_01", "MH_03", "MH_04", "MH_05")]


def load_thumbs():
    with np.load(Path(__file__).resolve().parent / "data" / "lt_thumbs.npz") as d:
        return SimpleNamespace(q={c: d[f"q_{c}"] for c in ("easy", "dark", "harsh")},
                               **{k: d[k] for k in ("db", "db_frame", "q_frame", "q_eval", "same_place", "q3", "same_place3")})

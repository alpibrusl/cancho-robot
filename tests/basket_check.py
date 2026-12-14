#!/usr/bin/env python3
"""The judge of round 6's targets (cancho-os docs/rounds.md, D1): `reach.in_basket` against a second implementation
in numpy, and `reach_env --basket` and `--half` through their pipe.

    python3 tests/basket_check.py <build/basket_driver> <build/reach_env>

A pose is one of the basket's when the gripper's tips are at x 0.14 to 0.16, y -0.06 to -0.02, z 0.10 to 0.17 m in
the arm's frame, its last link points down within 40 degrees of the vertical, the tips are inside the workspace
bound, and no capsule of the arm comes within the margin of the tower or the tray (safety.cho's geometry, at the left
mount). Here the kinematics are the URDF's (as tests/fitcam_check.py reads them), the distances are computed
another way (closest points of segments; the box by sampling the segment finely), and a pose within a hair of any
bound is left out rather than judged.

What it holds: the ready pose is the basket's for both; on 4,000 drawn poses the driver and numpy agree, with
both answers and each clause deciding some; every target `--basket` draws, read back through the pipe, is in the
zone, and every basket episode begins at the ready pose; `--half` gives an even seed stage 0's target and rest to the
byte and an odd one a basket target; the shoulder pushed up stops at the basket box's -54 degrees in a basket
environment and at stage 0's -80 in the other; a bad flag ends 2.

Prints one `ok` line a check and ends 0, or says what failed and ends 1.
"""

import importlib.util
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("fitcam_check", HERE / "fitcam_check.py")
fc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fc)

MOUNT = np.array([-0.135, 0.123, 0.76])          # sim.left_mount, yaw 0
RADII = [0.06, 0.055, 0.05, 0.05, 0.055, 0.035]  # safety.link_radius(i + 1); the gripper's as measured 2026-12-12
TOWER = (np.array([-0.135, 0.0, 0.76]), np.array([-0.135, 0.0, 1.168]), 0.04)
TRAY_HALF = np.array([0.175, 0.225])
TRAY_Z = 0.76
MARGIN = 0.01
ZONE = ((0.14, 0.16), (-0.06, -0.02), (0.10, 0.17))
DOWN = -0.766
READY = [19, -59, 29, 97, 8]   # reach.ready


def fail(why):
    print("FAILED: " + why)
    sys.exit(1)


def ok(what):
    print("ok " + what)


def frames(degrees):
    t = np.eye(4)
    pts = [t[:3, 3].copy()]
    k = 0
    for name, xyz, r, axis, kind in fc.CHAIN:
        m = np.eye(4)
        m[:3, :3] = fc.rpy(*r)
        m[:3, 3] = xyz
        q = np.eye(4)
        if kind != "fixed":
            q[:3, :3] = fc.about(axis, np.deg2rad(degrees[k]))
            k += 1
        t = t @ m @ q
        pts.append(t[:3, 3].copy())
    return np.array(pts)


def segment_gap(p1, q1, p2, q2):
    """The least distance between two segments, by their closest points (Ericson 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0:
        t, s = 0.0, np.clip(-c / a, 0, 1)
    elif t > 1:
        t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return np.linalg.norm(p1 + d1 * s - (p2 + d2 * t))


def box_gap(p, q):
    """The least signed distance from the segment p..q to the tray's box, sampled every few micrometres."""
    s = np.linspace(0, 1, 20001)[:, None]
    x = p + (q - p) * s
    d = np.c_[np.abs(x[:, :2]) - TRAY_HALF, np.abs(x[:, 2:] - TRAY_Z / 2) - TRAY_Z / 2]
    outside = np.linalg.norm(np.maximum(d, 0), axis=1)
    inside = np.minimum(d.max(axis=1), 0)
    return (outside + inside).min()


def clearance(degrees):
    """The least gap less the margin of the arm's capsules to the tower and the tray: under 0 is a hit."""
    world = frames(degrees) + MOUNT
    # the gripper's capsule ends at its tip: its segment stops one radius short of it (safety.tip_link)
    tip = world[6] - world[5]
    length = np.linalg.norm(tip)
    world[6] = world[5] + tip * (max(length - RADII[5], 0.0) / length)
    least = np.inf
    for i in range(6):
        if i > 0:
            least = min(least, segment_gap(world[i], world[i + 1], TOWER[0], TOWER[1]) - RADII[i] - TOWER[2])
        if i >= 2:
            least = min(least, box_gap(world[i], world[i + 1]) - RADII[i])
    return least - MARGIN


def judge(degrees):
    """(answer, how near a bound it is, the clause that decided) for one pose."""
    pts = frames(degrees)
    tip = pts[6]
    near = np.inf
    for v, (lo, hi) in zip(tip, ZONE):
        near = min(near, abs(v - lo), abs(v - hi))
    if any(v < lo or v > hi for v, (lo, hi) in zip(tip, ZONE)):
        return False, near, "zone"
    d = tip - pts[5]
    cos = d[2] / np.linalg.norm(d)
    near = min(near, abs(cos - DOWN))
    if cos > DOWN:
        return False, near, "down"
    gap = clearance(degrees)
    near = min(near, abs(gap))
    if gap < 0:
        return False, near, "hit"
    return True, near, "kept"


def main():
    if len(sys.argv) != 3:
        fail("usage: basket_check.py <basket_driver> <reach_env>")
    driver, env = sys.argv[1], sys.argv[2]
    rng = np.random.default_rng(6)
    # the basket's draw box, a wider one, and one that turns the arm left into the tower
    boxes = [([9, -92, 0, 75, -20], [30, -54, 66, 100, 40]), ([-30, -100, -5, 60, -20], [40, -40, 90, 100, 40]),
             ([-60, -95, 0, 70, -20], [-20, -50, 70, 100, 40])]
    poses = np.vstack([rng.uniform(lo, hi, (1500 if k < 2 else 1000, 5)) for k, (lo, hi) in enumerate(boxes)])
    poses = np.round(poses, 3)
    text = "\n".join(" ".join(str(int(round(v * 1000))) for v in q) for q in poses) + "\n"
    out = subprocess.run([driver], input=text, capture_output=True, text=True)
    lines = out.stdout.split("\n")
    if out.returncode != 0 or lines[0] != "ready 1":
        fail("the driver ended %d, first line %r" % (out.returncode, lines[0]))
    ready = judge(READY)
    if not ready[0]:
        fail("numpy says the ready pose is not the basket's: %s" % ready[2])
    ok("the ready pose %s is the basket's for both" % (READY,))

    answers = [l.split() for l in lines[1:1 + len(poses)]]
    if len(answers) != len(poses) or any(len(a) != 2 for a in answers):
        fail("the driver answered %d of %d poses, or not two bits each" % (len(answers), len(poses)))
    have = [int(a[0]) for a in answers]
    clear = [int(a[1]) for a in answers]
    counted = {"zone": 0, "down": 0, "kept": 0}
    judged = 0
    for q, h in zip(poses, have):
        yes, near, why = judge(q)
        if near < 2e-4:
            continue
        judged += 1
        counted[why] += 1
        if bool(h) != yes:
            fail("pose %s: the driver says %d, numpy %s (%s)" % (q.tolist(), h, yes, why))
        if why == "hit":
            fail("pose %s is in the zone, points down and hits: the zone is not what rounds.md says" % q.tolist())
    if min(counted.values()) < 20:
        fail("a clause decided too few poses: %s" % counted)
    ok("on %d drawn poses (%d near a bound left out) in_basket is numpy's: %s; none in the zone hits" % (
        judged, len(poses) - judged, counted))
    hits = [0, 0]
    for q, c in zip(poses, clear):
        gap = clearance(q)
        if abs(gap) < 2e-4:
            continue
        if bool(c) != (gap >= 0):
            fail("pose %s: clear_at_left says %d, numpy's gap less the margin is %.2f mm" % (q.tolist(), c, gap * 1000))
        hits[int(gap >= 0)] += 1
    if min(hits) < 100:
        fail("too few hits or misses to judge clear_at_left: %s" % hits)
    ok("clear_at_left is numpy's on every pose: %d hit the tower or the tray, %d are clear" % tuple(hits))

    def first_lines(words, n, seed):
        p = subprocess.run([env] + words + [str(n), str(seed)], input="", capture_output=True, text=True)
        if p.returncode != 0:
            fail("reach_env %s ended %d" % (words, p.returncode))
        rows = [[int(x) for x in l.split()] for l in p.stdout.split("\n")[1:1 + n]]
        return rows, p.stdout.split("\n")[1:1 + n]

    def target(row):
        tips = frames([v / 1000 for v in row[:5]])[6]
        return tips + np.array(row[5:8]) / 1e6

    rows, _ = first_lines(["--basket"], 300, 1)
    for row in rows:
        t = target(row)
        if any(v < lo - 1e-6 or v > hi + 1e-6 for v, (lo, hi) in zip(t, ZONE)):
            fail("a --basket target is outside the zone: %s" % (t * 1000).round(1).tolist())
        if any(abs(row[j] / 1000 - READY[j]) > 0.1 for j in range(5)):
            fail("a --basket episode begins at %s, not the ready pose" % row[:5])
    ok("the 300 targets --basket draws (seeds 1 to 300) are all in the zone, and each episode begins at ready")

    half, half_text = first_lines(["--half"], 40, 10)
    plain, plain_text = first_lines([], 40, 10)
    for e in range(40):
        if (10 + e) % 2 == 0:
            if half_text[e] != plain_text[e]:
                fail("--half's even seed %d is not stage 0's: %r against %r" % (10 + e, half_text[e], plain_text[e]))
        else:
            t = target(half[e])
            if any(v < lo - 1e-6 or v > hi + 1e-6 for v, (lo, hi) in zip(t, ZONE)):
                fail("--half's odd seed %d drew outside the zone" % (10 + e))
    ok("--half: even seeds are stage 0's to the byte, odd seeds draw in the basket")

    def shoulder_after(words):
        p = subprocess.Popen([env] + words + ["1", "3"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        p.stdout.readline()
        p.stdout.readline()
        most = -10 ** 9
        for _ in range(60):
            p.stdin.write("0 1000 0 0 0\n")
            p.stdin.flush()
            row = [int(x) for x in p.stdout.readline().split()]
            if row[1] == 1:
                break
            most = row[4 + 1]
        p.stdin.close()
        p.wait()
        return most

    s0, s1 = shoulder_after([]), shoulder_after(["--basket"])
    if not (-82000 <= s0 <= -79500 and -56000 <= s1 <= -53500):
        fail("the shoulder pushed up 60 cycles reached %d mdeg in stage 0 and %d in the basket" % (s0, s1))
    ok("the shoulder pushed up stops at stage 0's -80 degrees (%d mdeg) and the basket's -54 (%d)" % (s0, s1))

    bad = subprocess.run([env, "--basket-only", "3", "1"], input="", capture_output=True, text=True).returncode
    late = subprocess.run([env, "3", "1", "--half"], input="", capture_output=True, text=True).returncode
    if bad != 2 or late != 2:
        fail("a bad flag ended %d, a flag after the seed %d" % (bad, late))
    ok("a flag that is not one, and a flag after the seed, each end 2")


if __name__ == "__main__":
    main()

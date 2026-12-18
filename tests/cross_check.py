#!/usr/bin/env python3
"""cross against numpy: the place of a thing from the pixels two or more pictures show it at.

Nothing here is shared with `tools/cross.cho` or `src/cross.cho`: the cameras are made up (pinholes, 640 x 480), the
arm's poses are `fitcam_check.forward`'s (numpy, from the arm's description), each projection is scaled and rounded as
fitcam and eye print theirs, and the point is numpy's least squares over the rays (`lstsq` on six or more equations,
where the tool inverts a 3 x 3 sum).

Checks (one `ok`/`FAIL` line each; the exit status is the number of failures):
  two still    forty points seen by two still cameras: within 20 micrometres of the point, the gap under 20
  held         forty points seen by a still camera and by the camera on the gripper at a pose of the arm: the same
  three held   twenty points seen from three poses of the gripper alone: the same
  numpy        forty points, every pixel moved by up to a pixel: within 2 micrometres of numpy's point, and the gap
               within 2 micrometres of the farthest of numpy's distances from that tool's point to the rays
  sign         every projection with its signs turned gives the same line
  apart        a second pixel 40 pixels off: `refused apart` with <most> 1000, `cross` with the same numbers with
               <most> 100000, exit 1 and 0
  alike        two pictures from 5 mm apart at half a metre: `refused alike`, exit 1
  behind       a point behind one camera: `refused behind`, exit 1
  bad          one view, nine views, eleven digits, a word for a number, a kind that is neither, a negative <most>,
               a singular projection: exit 2 and no `cross` line

Usage:  python3 tests/cross_check.py build/cross
"""
import subprocess
import sys

import numpy as np

from fitcam_check import forward


def looking(eye, at, f):
    z = at - eye
    z = z / np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    if np.linalg.norm(x) < 1e-9:
        x = np.array([0, 1.0, 0])
    x /= np.linalg.norm(x)
    r = np.vstack([x, np.cross(z, x), z])
    return np.array([[f, 0, 320.0], [0, f, 240.0], [0, 0, 1]]) @ np.hstack([r, (-r @ eye)[:, None]])


def on_gripper(f, tilt):
    """Gripper metres to pixels: a camera 14 cm behind the jaws' tips, looking along them, turned a little."""
    z = np.array([0.25, 0.03 + tilt, 0.97])
    z /= np.linalg.norm(z)
    x = np.cross([0.97, 0.0, -0.25], z)
    x /= np.linalg.norm(x)
    r = np.vstack([-x, np.cross(z, -x), z])
    return np.array([[f, 0, 320.0], [0, f, 240.0], [0, 0, 1]]) @ np.hstack([r, (-r @ np.array([-0.045, -0.006, -0.14]))[:, None]])


def printed(p):
    return [int(round(v)) for v in (p / np.abs(p).max() * 1e9).ravel()]


def as_printed(p):
    return np.array(printed(p), dtype=float).reshape(3, 4)


def in_base(pg, degrees):
    t = forward(degrees)
    inv = np.eye(4)
    inv[:3, :3] = t[:3, :3].T
    inv[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return pg @ inv


def pixel(p, x):
    h = p @ np.append(x, 1.0)
    return h[:2] / h[2], h[2]


def numpy_point(ps, uvs):
    """The point nearest to the rays: numpy's least squares on, for each ray, the part of X - c across it."""
    a, b = [], []
    for p, (u, v) in zip(ps, uvs):
        m = p[:, :3]
        c = -np.linalg.solve(m, p[:, 3])
        d = np.linalg.solve(m, [u, v, 1.0])
        d /= np.linalg.norm(d)
        across = np.eye(3) - np.outer(d, d)
        a.append(across)
        b.append(across @ c)
    return np.linalg.lstsq(np.vstack(a), np.concatenate(b), rcond=None)[0]


def off(p, uv, x):
    """How far x is from the ray through uv."""
    m = p[:, :3]
    c = -np.linalg.solve(m, p[:, 3])
    d = np.linalg.solve(m, [uv[0], uv[1], 1.0])
    d /= np.linalg.norm(d)
    w = x - c
    return np.linalg.norm(w - (w @ d) * d)


def base(p, uv):
    return ["base"] + printed(p) + [int(round(uv[0] * 1000)), int(round(uv[1] * 1000))]


def held(pg, degrees, uv):
    return ["held"] + printed(pg) + [int(round(d * 1000)) for d in degrees] + [int(round(uv[0] * 1000)), int(round(uv[1] * 1000))]


def run(tool, args):
    p = subprocess.run([tool] + [str(a) for a in args], capture_output=True, timeout=60)
    return p.returncode, p.stdout.decode()


def answer(out):
    w = out.split()
    if len(w) == 6 and w[0] == "cross" and w[4] == "gap":
        return np.array([int(v) for v in w[1:4]]) / 1e6, int(w[5])
    return None


POSES = [[-3.0, -47.0, 47.0, 100.0, 8.0], [10.0, -40.0, 40.0, 95.0, 0.0], [-15.0, -55.0, 60.0, 90.0, -10.0], [4.0, -30.0, 50.0, 85.0, 5.0]]


def main():
    tool = sys.argv[1]
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(("ok   " if ok else "FAIL ") + name + ": " + detail)

    rng = np.random.default_rng(7)
    lo, hi = np.array([0.10, -0.12, 0.0]), np.array([0.30, 0.12, 0.25])
    middle = (lo + hi) / 2
    tower = looking(np.array([-0.10, 0.0, 0.55]), middle, 520.0)
    side = looking(np.array([0.25, 0.50, 0.30]), middle, 600.0)
    cam = on_gripper(530.0, 0.0)

    def exact(name, count, views_of):
        worst, gap, bad = 0.0, 0, 0
        for _ in range(count):
            for _ in range(200):
                x = rng.uniform(lo, hi)
                views = views_of(x)
                if views is not None:
                    break
            code, out = run(tool, [1000] + sum(views, []))
            got = answer(out)
            if code != 0 or got is None:
                bad += 1
                continue
            worst = max(worst, np.linalg.norm(got[0] - x) * 1e6)
            gap = max(gap, got[1])
        check(name, bad == 0 and worst <= 20 and gap <= 20, "%d points, the farthest %.1f um off, the widest gap %d um, %d not answered" % (count, worst, gap, bad))

    def seen(p, x):
        uv, depth = pixel(p, x)
        return uv if depth > 0.03 and 0 <= uv[0] <= 639 and 0 <= uv[1] <= 479 else None

    def two_still(x):
        a, b = seen(tower, x), seen(side, x)
        return None if a is None or b is None else [base(tower, a), base(side, b)]

    def one_held(x):
        pose = POSES[int(rng.integers(len(POSES)))]
        a, b = seen(tower, x), seen(in_base(cam, pose), x)
        return None if a is None or b is None else [base(tower, a), held(cam, pose, b)]

    def three_held(x):
        uvs = [seen(in_base(cam, pose), x) for pose in POSES[:3]]
        return None if any(uv is None for uv in uvs) else [held(cam, pose, uv) for pose, uv in zip(POSES, uvs)]

    exact("two still", 40, two_still)
    exact("held", 40, one_held)
    exact("three held", 20, three_held)

    worst, gap_off, bad = 0.0, 0.0, 0
    for _ in range(40):
        while True:
            x = rng.uniform(lo, hi)
            a, b = seen(tower, x), seen(side, x)
            if a is not None and b is not None:
                break
        a, b = a + rng.uniform(-1, 1, 2), b + rng.uniform(-1, 1, 2)
        a, b = np.round(a * 1000) / 1000, np.round(b * 1000) / 1000
        code, out = run(tool, [100000] + base(tower, a) + base(side, b))
        got = answer(out)
        if code != 0 or got is None:
            bad += 1
            continue
        ps = [as_printed(tower), as_printed(side)]
        worst = max(worst, np.linalg.norm(got[0] - numpy_point(ps, [a, b])) * 1e6)
        gap_off = max(gap_off, abs(got[1] - max(off(p, uv, got[0]) for p, uv in zip(ps, [a, b])) * 1e6))
    check("numpy", bad == 0 and worst <= 2 and gap_off <= 2, "40 points, the farthest %.1f um from numpy's, the gap %.1f um from numpy's, %d not answered" % (worst, gap_off, bad))

    x = middle + [0.02, -0.03, 0.01]
    a, b = pixel(tower, x)[0], pixel(in_base(cam, POSES[0]), x)[0]
    plain = run(tool, [1000] + base(tower, a) + held(cam, POSES[0], b))
    turned = run(tool, [1000] + base(-tower, a) + held(-cam, POSES[0], b))
    check("sign", plain[0] == 0 and plain == turned and answer(plain[1]) is not None, "%r and %r" % (plain[1].strip(), turned[1].strip()))

    a, b = pixel(tower, x)[0], pixel(side, x)[0] + [0, 40]
    near = run(tool, [1000] + base(tower, a) + base(side, b))
    far = run(tool, [100000] + base(tower, a) + base(side, b))
    check("apart", near[0] == 1 and near[1].startswith("refused apart ") and far[0] == 0 and far[1].split()[1:] == near[1].split()[2:] and int(far[1].split()[5]) > 1000,
          "%r, and with more allowed %r" % (near[1].strip(), far[1].strip()))

    beside = looking(np.array([-0.10, 0.005, 0.55]), middle, 520.0)
    code, out = run(tool, [100000] + base(tower, pixel(tower, x)[0]) + base(beside, pixel(beside, x)[0]))
    check("alike", code == 1 and out == "refused alike\n", "exit %d, %r" % (code, out.strip()))

    # a point behind the second camera: its pixel is where the camera would put the point if it saw backwards
    back = looking(np.array([0.20, 0.0, 0.10]), np.array([0.20, 0.0, 1.0]), 500.0)
    under = np.array([0.22, 0.03, -0.20])
    code, out = run(tool, [100000] + base(tower, pixel(tower, under)[0]) + base(back, pixel(back, under)[0]))
    check("behind", code == 1 and out == "refused behind\n", "exit %d, %r" % (code, out.strip()))

    a, b = base(tower, pixel(tower, x)[0]), base(side, pixel(side, x)[0])
    flat = ["base"] + [1, 2, 3, 4, 2, 4, 6, 8, 0, 0, 1, 5] + a[13:]
    cases = {
        "one view": [1000] + a,
        "nine views": [1000] + a * 9,
        "eleven digits": [1000] + a[:5] + [12345678901] + a[6:] + b,
        "a word": [1000] + a[:5] + ["six"] + a[6:] + b,
        "a kind": [1000] + ["side"] + a[1:] + b,
        "a negative most": [-1] + a + b,
        "no most": a + b,
        "a view cut short": [1000] + a + b[:-1],
        "singular": [1000] + flat + b,
    }
    wrong = [name for name, args in cases.items() if (lambda r: r[0] != 2 or "cross " in r[1].split("\n")[0][:6])(run(tool, args))]
    check("bad", not wrong, "%d cases, wrong: %s" % (len(cases), ", ".join(wrong) or "none"))

    return results.count(False)


if __name__ == "__main__":
    sys.exit(main())

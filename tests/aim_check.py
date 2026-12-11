#!/usr/bin/env python3
"""aim against numpy (cancho-os docs/camera-reach.md, C3 and section 9).

Nothing here is shared with `tools/aim.cho`: the cameras are made up (pinholes, 640 x 480, from above the box looking
down, and one 15 degrees above the box), each projection is scaled and rounded as fitcam prints it, and the point is numpy's
own intersection of the ray with the height, by least squares on the projection's two equations.

Checks (one `ok`/`FAIL` line each; the exit status is the number of failures):
  exact     twenty points in round 5's targets, seen by three cameras from above: each within 2 micrometres of the
            point, its height plus the lift exactly
  numpy     the same on twenty pixels about the targets' pixels (40 pixels on each side): within 2 micrometres of numpy's intersection, or
            `refused outside` with numpy's numbers within 2 micrometres when numpy's point is outside the targets
  sign      the projection with every sign turned gives the same lines
  level     a camera 15 degrees above the box, its rays within 20 degrees of level: `refused level`, exit 1
  behind    a height above a camera looking down: `refused behind`, exit 1
  bad       eleven digits, a word, too few numbers, a negative height: exit 2 and no `aim` line

Usage:  python3 tests/aim_check.py build/aim
"""
import subprocess
import sys

import numpy as np

LO = np.array([0.060, -0.024, 0.306])
HI = np.array([0.150, 0.005, 0.343])


def camera(eye, at, f):
    z = at - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    if np.linalg.norm(x) < 1e-9:
        x = np.array([0, 1.0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    r = np.vstack([x, y, z])
    k = np.array([[f, 0, 320.0], [0, f, 240.0], [0, 0, 1]])
    p = k @ np.hstack([r, (-r @ eye)[:, None]])
    return p / np.abs(p).max()


def printed(p):
    return [int(round(v * 1e9)) for v in p.ravel()]


def pixel(p, x):
    h = p @ np.append(x, 1.0)
    return h[:2] / h[2]


def numpy_point(p, u, v, height):
    """X and Y where the ray through (u, v) meets z = height: P [X Y h 1] is parallel to (u, v, 1)."""
    a = np.array([p[0, :2] - u * p[2, :2], p[1, :2] - v * p[2, :2]])
    b = -np.array([p[0, 2] * height + p[0, 3] - u * (p[2, 2] * height + p[2, 3]),
                   p[1, 2] * height + p[1, 3] - v * (p[2, 2] * height + p[2, 3])])
    return np.linalg.solve(a, b)


def run(tool, args):
    p = subprocess.run([tool] + [str(a) for a in args], capture_output=True, timeout=60)
    return p.returncode, p.stdout.decode()


def main():
    tool = sys.argv[1]
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(("ok   " if ok else "FAIL ") + name + ": " + detail)

    rng = np.random.default_rng(1)
    middle = (LO + HI) / 2
    above = [camera(middle + d, middle, f) for d, f in
             (([0.17, 0.02, 0.22], 254.0), ([0.0, 0.25, 0.35], 400.0), ([0.30, -0.10, 0.30], 600.0))]
    lift = 30000

    worst = 0.0
    ok = True
    for p in above:
        for _ in range(20):
            x = rng.uniform(LO, HI)
            x[2] -= 0.03
            u, v = pixel(p, x)
            height = int(round(x[2] * 1e6))
            code, out = run(tool, printed(p) + [int(round(u * 1000)), int(round(v * 1000)), height, lift])
            w = out.split()
            if code != 0 or len(w) != 4 or w[0] != "aim":
                ok = False
                continue
            got = np.array([int(c) for c in w[1:]]) / 1e6
            worst = max(worst, np.abs(got[:2] - x[:2]).max())
            ok = ok and int(w[3]) == height + lift
    check("exact", ok and worst <= 2e-6, f"largest {worst * 1e6:.2f} um")

    worst = 0.0
    ok = True
    told = {"aim": 0, "outside": 0}
    for p in above:
        q = np.array(printed(p), float).reshape(3, 4)
        corners = np.array([pixel(p, np.array([a, b, c])) for a in (LO[0], HI[0]) for b in (LO[1], HI[1]) for c in (LO[2] - 0.03, HI[2] - 0.03)])
        for _ in range(20):
            u, v = rng.uniform(corners.min(axis=0) - 40, corners.max(axis=0) + 40)
            ui, vi = int(round(u * 1000)), int(round(v * 1000))
            height = int(rng.uniform(0.276, 0.313) * 1e6)
            xy = numpy_point(q, ui / 1000, vi / 1000, height / 1e6)
            want = [int(round(xy[0] * 1e6)), int(round(xy[1] * 1e6)), height + lift]
            inside = 60000 <= want[0] <= 150000 and -24000 <= want[1] <= 5000 and 306000 <= want[2] <= 343000
            code, out = run(tool, printed(p) + [ui, vi, height, lift])
            w = out.split()
            if inside:
                good = code == 0 and w[0] == "aim"
                told["aim"] += 1
            else:
                good = code == 1 and w[:2] == ["refused", "outside"]
                told["outside"] += 1
            if not good:
                ok = False
                continue
            nums = [int(c) for c in w[-3:]]
            worst = max(worst, abs(nums[0] - want[0]), abs(nums[1] - want[1]))
            ok = ok and nums[2] == want[2]
    check("numpy", ok and worst <= 2 and min(told.values()) >= 5, f"largest {worst} um, {told['aim']} aims and {told['outside']} outside")

    p = above[0]
    x = middle - [0, 0, 0.03]
    u, v = pixel(p, x)
    args = [int(round(u * 1000)), int(round(v * 1000)), int(x[2] * 1e6), lift]
    a = run(tool, printed(p) + args)
    b = run(tool, [-c for c in printed(p)] + args)
    check("sign", a == b and a[0] == 0, f"{a[1].strip()!r} and {b[1].strip()!r}")

    level = camera(middle + [0.45, 0.10, 0.12], middle, 321.0)
    u, v = pixel(level, middle)
    code, out = run(tool, printed(level) + [int(u * 1000), int(v * 1000), int(middle[2] * 1e6), lift])
    check("level", code == 1 and out.strip() == "refused level", f"exit {code}, {out.strip()!r}")

    u, v = pixel(p, middle)
    code, out = run(tool, printed(p) + [int(u * 1000), int(v * 1000), 900000, lift])
    check("behind", code == 1 and out.strip() == "refused behind", f"exit {code}, {out.strip()!r}")

    good = printed(p) + [int(u * 1000), int(v * 1000), 280000, lift]
    bad = [good[:-1] + ["12345678901"], good[:3] + ["x"] + good[4:], good[:-1], good[:-2] + [-1, lift]]
    codes = []
    for args in bad:
        code, out = run(tool, args)
        codes.append(code == 2 and not any(line.startswith("aim ") for line in out.splitlines()))
    check("bad", all(codes), " ".join("yes" if c else "NO" for c in codes))

    sys.exit(results.count(False))


if __name__ == "__main__":
    main()

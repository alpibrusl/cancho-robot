#!/usr/bin/env python3
"""miss against numpy (cancho-os docs/camera-reach.md, C3 and section 9).

Nothing here is shared with `tools/miss.cho`: the forward kinematics is tests/fitcam_check.py's own, from the URDF,
the cameras are made up (pinholes from above the box), and the sticker's pixel is projected by numpy.

Checks (one `ok`/`FAIL` line each; the exit status is the number of failures):
  agree     twenty poses drawn in round 5's box, the sticker where the angles put it: `picture` and `servos` within
            2 micrometres of the tips less the aim, `apart` at most 2 micrometres
  moved     the same poses, the arm 1 to 9 mm away from where its angles say, across: `picture` within 2 micrometres
            of where it really is, `servos` of where the angles say, `apart` the move within 2 micrometres
  sign      the projection with every sign turned gives the same lines
  level     a camera 15 degrees above the box: `refused level`, exit 1
  bad       a word, too few numbers, eleven digits: exit 2 and no `picture` line

Usage:  python3 tests/miss_check.py build/miss
"""
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aim_check import camera, printed  # noqa: E402
from fitcam_check import BOX, forward  # noqa: E402

OFFSET = np.array([0.004, -0.020, 0.012])


def pixel(p, x):
    h = p @ np.append(x, 1.0)
    return h[:2] / h[2]


def run(tool, args):
    p = subprocess.run([tool] + [str(a) for a in args], capture_output=True, timeout=60)
    return p.returncode, p.stdout.decode()


def lines(out):
    got = {}
    for line in out.splitlines():
        w = line.split()
        if w and w[0] in ("picture", "servos", "apart"):
            got[w[0]] = [int(v) for v in w[1:]]
    return got


def main():
    tool = sys.argv[1]
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(("ok   " if ok else "FAIL ") + name + ": " + detail)

    rng = np.random.default_rng(4)
    middle = np.array([0.105, -0.010, 0.325])
    cam = camera(middle + [0.17, 0.02, 0.22], middle, 254.0)
    off_um = [int(round(v * 1e6)) for v in OFFSET]
    poses = [np.round([rng.uniform(lo, hi) for lo, hi in BOX], 3) for _ in range(20)]

    def case(q, move):
        t = forward(q)
        tips = t[:3, 3]
        aim = tips + rng.uniform(-0.01, 0.01, 3)
        aim_um = [int(round(v * 1e6)) for v in aim]
        sticker = t[:3, :3] @ (np.array(off_um) / 1e6) + tips + move
        u, v = pixel(cam, sticker)
        args = printed(cam) + off_um + aim_um + [int(round(a * 1000)) for a in q] + [int(round(u * 1000)), int(round(v * 1000))]
        return run(tool, args), tips, aim_um

    worst = 0.0
    ok = True
    for q in poses:
        (code, out), tips, aim_um = case(q, np.zeros(3))
        g = lines(out)
        want = (tips - np.array(aim_um) / 1e6) * 1e6
        if code != 0 or len(g) != 3:
            ok = False
            continue
        worst = max(worst, np.abs(np.array(g["picture"][:3]) - want).max(), np.abs(np.array(g["servos"][:3]) - want).max(), g["apart"][0])
    check("agree", ok and worst <= 2, f"largest {worst:.1f} um")

    worst = 0.0
    ok = True
    for q in poses:
        move = np.append(rng.uniform(-0.006, 0.006, 2), 0.0)
        while np.linalg.norm(move) < 0.001:
            move = np.append(rng.uniform(-0.006, 0.006, 2), 0.0)
        (code, out), tips, aim_um = case(q, move)
        g = lines(out)
        if code != 0 or len(g) != 3:
            ok = False
            continue
        real = (tips + move - np.array(aim_um) / 1e6) * 1e6
        said = (tips - np.array(aim_um) / 1e6) * 1e6
        worst = max(worst, np.abs(np.array(g["picture"][:3]) - real).max(), np.abs(np.array(g["servos"][:3]) - said).max(),
                    abs(g["apart"][0] - np.linalg.norm(move) * 1e6))
    check("moved", ok and worst <= 2, f"largest {worst:.1f} um")

    q = poses[0]
    t = forward(q)
    u, v = pixel(cam, t[:3, :3] @ OFFSET + t[:3, 3])
    rest = off_um + [100000, -10000, 320000] + [int(round(a * 1000)) for a in q] + [int(round(u * 1000)), int(round(v * 1000))]
    a = run(tool, printed(cam) + rest)
    b = run(tool, [-c for c in printed(cam)] + rest)
    check("sign", a == b and a[0] == 0, f"{a[1].split()[:5]} and {b[1].split()[:5]}")

    level = camera(middle + [0.45, 0.10, 0.12], middle, 321.0)
    u, v = pixel(level, t[:3, :3] @ OFFSET + t[:3, 3])
    rest_level = rest[:-2] + [int(round(u * 1000)), int(round(v * 1000))]
    code, out = run(tool, printed(level) + rest_level)
    check("level", code == 1 and out.strip() == "refused level", f"exit {code}, {out.strip()!r}")

    good = printed(cam) + rest
    bad = [good[:5] + ["x"] + good[6:], good[:-1], good[:-1] + ["12345678901"]]
    codes = []
    for args in bad:
        code, out = run(tool, args)
        codes.append(code == 2 and "picture" not in lines(out))
    check("bad", all(codes), " ".join("yes" if c else "NO" for c in codes))

    sys.exit(results.count(False))


if __name__ == "__main__":
    main()

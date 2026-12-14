#!/usr/bin/env python3
"""eye (tools/eye.cho, src/handeye.cho) against numpy and scipy (cancho-os docs/gripper.md, section 12).

    python3 tests/eye_check.py build/eye

Nothing here is shared with the module: the forward kinematics is tests/fitcam_check.py's, read from the URDF; the
camera on the gripper, the cap and the poses are made up here; the reference answers are scipy's `least_squares`. No
real picture is used. One `ok`/`FAIL` line a check, and the exit status is the number of failures.
"""
import subprocess
import sys

import numpy as np
from scipy.optimize import least_squares

from fitcam_check import forward, rows_of

CAP = np.array([0.117, 0.001, 0.028])
OVER = [-3, -47, 47, 100, 8]
BOX = [(-17, 6), (-62, -42), (38, 58), (82, 112), (-22, 30)]


def inverse(degrees):
    t = forward(degrees)
    return t[:3, :3].T, -t[:3, :3].T @ t[:3, 3]


def in_gripper(degrees, x):
    r, t = inverse(degrees)
    return r @ x + t


def camera():
    """A 640 x 480 camera 15 cm behind the jaws' tips and 5 cm beside them, carried by the gripper, that sees the cap at
    OVER a little off its middle."""
    tip = in_gripper(OVER, CAP)
    back = np.array([0.02, 0.05, -0.16])
    z = (tip + [0.004, 0.003, 0]) - back
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.1, 1.0, 0.0])
    x /= np.linalg.norm(x)
    r = np.vstack([x, np.cross(z, x), z])
    k = np.array([[492.0, 0, 320], [0, 492.0, 240], [0, 0, 1]])
    return k @ np.hstack([r, (-r @ back)[:, None]])


P = camera()


def see(p, degrees, x):
    h = p @ np.append(in_gripper(degrees, x), 1.0)
    return h[:2] / h[2], h[2]


def poses(rng, n, x=CAP):
    out = []
    while len(out) < n:
        q = np.round([rng.uniform(lo, hi) for lo, hi in BOX], 3)
        px, depth = see(P, q, x)
        if depth > 0.05 and 0 < px[0] < 640 and 0 < px[1] < 480:
            out.append(q)
    return np.array(out)


def looks(q, x, rng=None, noise=0.0):
    px = np.array([see(P, a, x)[0] for a in q])
    if noise:
        px = px + rng.normal(0, noise, px.shape)
    return np.round(px, 3)


def run(tool, args, text=""):
    done = subprocess.run([tool] + [str(a) for a in args], input=text.encode(), capture_output=True, timeout=120)
    return done.returncode, done.stdout.decode()


def parse(out):
    return {w[0]: [int(v) for v in w[1:]] for w in (l.split() for l in out.splitlines()) if w and w[0] != "refused"}


def main():
    tool = sys.argv[1]
    failures = []

    def check(name, good, detail):
        print(("ok   " if good else "FAIL ") + name + ": " + detail)
        if not good:
            failures.append(name)

    rng = np.random.default_rng(11)

    # exact: no noise, the cap and the held looks found
    q = poses(rng, 30)
    px = looks(q, CAP)
    roles = [2 if i % 5 == 4 else 1 for i in range(30)]
    code, out = run(tool, ["fit"], rows_of(q, px, roles))
    g = parse(out)
    off = np.abs(np.array(g.get("place", [0, 0, 0])) / 1e6 - CAP).max() if code == 0 else 1
    check("exact", code == 0 and off < 5e-5 and g["fit"][0] == 24 and g["held"][0] == 6 and g["held"][2] < 10,
          "exit %d, the cap off by %.1f um, held %s" % (code, off * 1e6, g.get("held")))
    place, projection = g.get("place", [0] * 3), g.get("projection", [0] * 12)

    # noisy: a pixel of noise; the fit no worse than scipy's, which starts from the truth
    noisy = looks(q, CAP, rng, 1.0)
    code, out = run(tool, ["fit"], rows_of(q, noisy, [1] * 30))
    n = parse(out)
    poses12 = [inverse(a) for a in q]

    def residual(th):
        x = np.array([r @ th[12:] + t for r, t in poses12])
        h = x @ th[:12].reshape(3, 4)[:, :3].T + th[[3, 7, 11]]
        return np.append((h[:, :2] / h[:, 2:3] - noisy).ravel(), 1e3 * (th[:12] @ th[:12] - 1.0))

    ref = least_squares(residual, np.concatenate([(P / np.linalg.norm(P)).ravel(), CAP]), x_scale="jac", max_nfev=4000)
    err = np.hypot(*(ref.fun[:60].reshape(30, 2).T))
    check("noisy", code == 0 and abs(n["fit"][1] - err.mean() * 1000) <= 2 and abs(n["fit"][2] - err.max() * 1000) <= 5
          and np.abs(np.array(n["place"]) / 1e6 - ref.x[12:]).max() < 1e-4,
          "mean and largest %s, scipy's %.0f %.0f; place from scipy's %.0f um" % (n.get("fit"), err.mean() * 1000, err.max() * 1000,
          np.abs(np.array(n.get("place", [0] * 3)) / 1e6 - ref.x[12:]).max() * 1e6))

    # moved: the cap somewhere else at the same height, one look and four, without noise
    for count, by in ((1, (0.015, -0.011)), (4, (-0.02, 0.018))):
        x = CAP + [by[0], by[1], 0]
        near = poses(rng, count, x)
        code, out = run(tool, ["moved"] + place + projection, rows_of(near, looks(near, x), [1] * count))
        m = parse(out)
        off = np.abs(np.array(m.get("moved", [9e6, 9e6])) / 1e6 - by).max()
        check("moved-%d" % count, code == 0 and off < 1e-4 and m["seen"][0] == count and m["seen"][2] < 50,
              "exit %d, %s of %s, off by %.1f um" % (code, m.get("moved"), [int(v * 1e6) for v in by], off * 1e6))

    # moved, with noise: scipy's answer for the same camera
    x = CAP + [0.012, 0.009, 0]
    near = poses(rng, 6, x)
    seen = looks(near, x, rng, 2.0)
    code, out = run(tool, ["moved"] + place + projection, rows_of(near, seen, [1, 2, 1, 2, 1, 2]))
    m = parse(out)
    p9, x0 = np.array(projection).reshape(3, 4) / 1e9, np.array(place) / 1e6
    ref = least_squares(lambda b: np.concatenate([see(p9, a, x0 + [b[0], b[1], 0])[0] - s for a, s in zip(near, seen)]), [0, 0], x_scale=1e-3)
    off = np.abs(np.array(m.get("moved", [9e6, 9e6])) / 1e6 - ref.x).max()
    check("moved-noisy", code == 0 and off < 5e-6 and m["seen"][0] == 6, "%s, from scipy's by %.1f um" % (m.get("moved"), off * 1e6))

    # aim: the point of the gripper the cap was at is put where the cap now is, the lean and the roll kept
    good = [-5, -39, 59, 83, 0]
    held = in_gripper(good, CAP)
    worst, kept = 0.0, True
    for by in ((0.0, 0.0), (0.02, 0.0), (-0.02, 0.01), (0.01, -0.03), (0.015, 0.025)):
        code, out = run(tool, ["aim"] + [v * 1000 for v in good] + [int(round(v * 1e6)) for v in CAP] + [int(round(v * 1e6)) for v in by])
        a = np.array(parse(out).get("goal", [0] * 5)) / 1000
        t = forward(a)
        worst = max(worst, np.linalg.norm(t[:3, :3] @ held + t[:3, 3] - CAP - [by[0], by[1], 0]))
        kept = kept and code == 0 and abs(a[1] + a[2] + a[3] - 103) < 0.003 and a[4] == 0 and (any(by) or list(a) == good)
    check("aim", kept and worst < 2e-5, "five moves, worst %.1f um" % (worst * 1e6))

    # steer: from where the arm stands (some way from what it was asked) to above and beside the moved cap. Numpy's own search
    # over every whole-degree pose about the answer must find none nearer, and the mark must be where its camera has it.
    def steer(asked, stand, by, up, side, looks_=None):
        row = looks_ or rows_of([stand], looks([stand], CAP + [by[0], by[1], 0]), [1])
        words = place + projection + [v * 1000 for v in good] + [int(round(up * 1e6)), int(round(side * 1e6))] + list(asked)
        return run(tool, ["steer"] + words, row)

    def tip_for(by, up, side):
        # where the gripper's own point must be for the cap to be at `held`, moved `side` along the jaws' opening
        t = least_squares(lambda a: [*(1e3 * (forward([*a, good[4]]) @ np.append(held - [0, side, 0], 1.0))[:3] - 1e3 * (CAP + [by[0], by[1], up])),
                                     a[1] + a[2] + a[3] - sum(good[1:4])], good[:4], xtol=1e-14, ftol=1e-14)
        return forward([*t.x, good[4]])[:3, 3]

    fine, worst = True, [0.0, 0.0, 0.0]
    for asked, lag, by, up, side in (
        ([-3, -47, 47, 100, 8], [-0.3, -0.2, 0.2, -0.3, 0.4], (0.012, -0.018), 0.035, 0.004),
        ([0, -34, 41, 97, 0], [-0.4, -0.1, 2.1, 0.3, 0.35], (0.008, 0.011), 0.015, 0.004),
        ([-6, -40, 55, 88, 0], [0.2, 1.2, -0.3, 0.1, 0.35], (0.0, 0.0), 0.0, 0.0),
    ):
        stand = np.round(np.array(asked) + lag, 3)
        code, out = steer(asked, stand, by, up, side)
        walk = [np.array([int(v) for v in l.split()[1:]]) for l in out.splitlines() if l.startswith("step")]
        told = parse(out)
        if code or not walk:
            fine = False
            break
        longest = max(np.abs(b - a).max() for a, b in zip([np.array(asked)] + walk, walk))
        there = walk[-1] + (stand - asked)
        want = tip_for(by, up, side)
        off = np.linalg.norm(forward(there)[:3, 3] - want)
        near = min(np.linalg.norm(forward(there + np.append(d, 0))[:3, 3] - want) for d in np.ndindex(3, 3, 3, 3) for d in [np.array(d) - 1]
                   if abs((there + np.append(d, 0))[1:4].sum() - sum(good[1:4])) < 2)
        mark = np.abs(np.array(told["mark"]) / 1000 - see(P, there, CAP + [by[0], by[1], 0])[0]).max()
        worst = [max(worst[0], off * 1e3), max(worst[1], abs(off * 1e6 - told["left"][0])), max(worst[2], mark)]
        fine = fine and longest <= 4 and off < 0.0021 and off <= near + 0.0012 and abs(off * 1e6 - told["left"][0]) < 20 and mark < 0.05
    check("steer", fine, "three stages: at most %.2f mm from the place, its own account off by %.1f um, the mark by %.3f pixels" % tuple(worst))
    still = [np.array(good) + [0.1, -0.2, 0.1, 0.1, 0]]
    code, out = steer(good, still[0], (0, 0), 0, 0)
    check("steer-there", code == 0 and out.count("step") == 0 and "moved 0 0" in out, "already there: %d steps" % out.count("step"))
    two_places = rows_of([OVER, OVER], [[300, 200], [340, 200]], [1, 1])
    for name, asked, stand, by, rows, want in (
        ("steer-lag", OVER, np.array(OVER) + [0, 0, 4.2, 0, 0], (0, 0), None, "refused lag"),
        ("steer-far", OVER, OVER, (0.045, -0.03), None, "refused far"),
        ("steer-poor", OVER, OVER, (0, 0), two_places, "refused poor 20000"),
        ("steer-none", OVER, OVER, (0, 0), " ", "refused rows 0"),
    ):
        code, out = steer(asked, stand, by, 0.02, 0.0, rows)
        check(name, code == 1 and out.strip() == want, "exit %d, %r" % (code, out.strip()[:40]))

    # shift: the gripper's own point carried by so much, the arm standing some way from what it was asked.
    fine, worst = True, 0.0
    for asked, lag, by in (([18, -28, 51, 82, 0], [-0.33, -0.13, 0.21, 0.2, 0.35], (0, 0, 0.014)), ([4, -30, 51, 83, 0], [-0.3, -0.15, 1.9, -0.36, 0.35], (0.004, -0.003, 0.01)),
                           ([15, -33, 40, 99, 1], [-0.3, -0.1, 2.1, 0.2, 0.2], (-0.01, 0.006, -0.02))):
        stand = np.round(np.array(asked) + lag, 3)
        code, out = run(tool, ["shift"] + [int(round(v * 1000)) for v in stand] + list(asked) + [int(round(v * 1e6)) for v in by], "")
        walk = [np.array([int(v) for v in l.split()[1:]]) for l in out.splitlines() if l.startswith("step")]
        if code or not walk:
            fine = False
            break
        there = walk[-1] + (stand - asked)
        off = np.linalg.norm(forward(there)[:3, 3] - forward(stand)[:3, 3] - by)
        longest = max(np.abs(b - a).max() for a, b in zip([np.array(asked)] + walk, walk))
        worst = max(worst, off * 1e3)
        fine = fine and longest <= 4 and off < 0.0015 and abs(off * 1e6 - parse(out)["left"][0]) < 20 and abs(there[1:4].sum() - stand[1:4].sum()) < 1.6 and walk[-1][4] == asked[4]
    check("shift", fine, "three moves: at most %.2f mm from the place" % worst)
    for name, words, want in (("shift-far", [17670, -28131, 51208, 82197, 351, 18, -28, 51, 82, 0, 0, 0, 60000], "refused far"),
                              ("shift-lag", [17670, -28131, 56208, 82197, 351, 18, -28, 51, 82, 0, 0, 0, 1000], "refused lag")):
        code, out = run(tool, ["shift"] + words, "")
        check(name, code == 1 and out.strip() == want, "exit %d, %r" % (code, out.strip()[:40]))

    fit_rows = rows_of(q, px, roles)

    # poor: looks no camera explains, looks held out that the fit misses, and two looks that put the cap in two places
    two = np.array([see(P, a, CAP + [s, 0, 0])[0] for a, s in zip(q[:2], (0.02, -0.02))])
    for name, args, text in (
        ("poor-fit", ["fit"], rows_of(q, looks(q, CAP, rng, 12.0), [1] * 30)),
        ("poor-held", ["fit"], rows_of(q, px + np.outer(np.array(roles) == 2, [6, 0]), roles)),
        ("poor-moved", ["moved"] + place + projection, rows_of(q[:2], two, [1, 1])),
    ):
        code, out = run(tool, args, text)
        check(name, code == 1 and out.startswith("refused poor ") and int(out.split()[2]) > 4000, "exit %d, %r" % (code, out.strip()[:40]))

    for name, args, text, want in (
        ("too-few", ["fit"], rows_of(q[:7], px[:7], [1] * 7), (1, "refused rows 7")),
        ("alike", ["fit"], rows_of(q[[0] * 12], px[[0] * 12], [1] * 12), (1, "refused alike")),
        ("short", ["fit"], fit_rows.rsplit(" ", 1)[0] + "\n", (2, "refused shape")),
        ("token", ["fit"], fit_rows.replace(" ", ". ", 1), (2, "refused shape")),
        ("no-look", ["moved"] + place + projection, "", (1, "refused rows 0")),
        ("argument", ["moved"] + ["1.5"] + place[1:] + projection, rows_of(q[:1], px[:1], [1]), (2, "refused shape")),
        ("moved-far", ["moved"] + place + projection, rows_of([OVER], looks([OVER], CAP + [0.052, 0, 0]), [1]), (1, "refused far")),
        ("far", ["aim"] + [v * 1000 for v in good] + [117000, 1000, 28000, 40000, 31000], "", (1, "refused far")),
        ("reach", ["aim", 0, 75000, -75000, 0, 0, 479343, -8, 115989, 49000, 0], "", (1, "refused reach")),
    ):
        code, out = run(tool, args, text)
        check(name, (code, out.strip()) == want, "exit %d, %r" % (code, out.strip()[:60]))

    sys.exit(len(failures))


if __name__ == "__main__":
    main()

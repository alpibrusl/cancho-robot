#!/usr/bin/env python3
"""fitcam against numpy and scipy (cancho-os docs/camera-reach.md, C2 and section 8).

Nothing here is shared with `src/camfit.cho`: the forward kinematics is read from the URDF (tests/fixtures/urdf) by
this file, the camera is made up (640 x 480, in front of the arm, looking at the box), the poses are drawn in round 5's
box, and the reference fit is scipy's `least_squares` of a pinhole from 27 starts of the offset, in metres and pixels
(fitcam starts from its own linear method).

Checks (one `ok`/`FAIL` line each; the exit status is the number of failures):
  exact       no noise: the held rows within 0.01 pixel of the truth, the offset within 10 micrometres
  minimum     no noise, eight rows to fit on: the held rows within 0.01 pixel
  noisy       half a pixel of noise: the held rows within 0.05 pixel of scipy's fit, the offset within 0.1 mm of scipy's
  pinhole     that fit's projection is one focal length, its centre at (320, 240), no skew (docs/camera-reach.md D6)
  report      the counts, the means and the largest errors are what the row lines say
  too-few     seven rows to fit on: `refused rows 7`, exit 1
  alike       twenty rows of one pose: `refused alike`, exit 1
  one-joint   twenty rows moving the first joint alone (the markers on one plane): `refused alike`, exit 1
  token       a number ending in a point: `refused shape`, exit 2
  short       the last row cut short: `refused shape`, exit 2
  role        a first number of 3: `refused shape`, exit 2
  too-many    201 rows: `refused shape`, exit 2

Usage:  python3 tests/fitcam_check.py build/fitcam
"""
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.linalg import rq
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

URDF = Path(__file__).resolve().parent / "fixtures" / "urdf" / "so101_new_calib.urdf"
BOX = [(-3, 18), (-102, -80), (75, 97), (-95, -74), (-20, 40)]
TRUE_OFFSET = np.array([0.012, -0.018, 0.021])


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def about(axis, q):
    axis = np.asarray(axis, float)
    n = np.linalg.norm(axis)
    if n == 0:
        return np.eye(3)
    k = axis / n
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(q) * kx + (1 - np.cos(q)) * kx @ kx


def chain():
    """The joints from base_link to gripper_frame_link, in order: (name, xyz, rpy, axis)."""
    root = ET.parse(URDF).getroot()
    by_child = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        a = j.find("axis")
        by_child[j.find("child").get("link")] = (
            j.get("name"), j.find("parent").get("link"),
            [float(v) for v in o.get("xyz").split()], [float(v) for v in o.get("rpy").split()],
            [float(v) for v in a.get("xyz").split()] if a is not None else [0, 0, 0], j.get("type"))
    out = []
    link = "gripper_frame_link"
    while link != "base_link":
        name, parent, xyz, r, axis, kind = by_child[link]
        out.append((name, xyz, r, axis, kind))
        link = parent
    return out[::-1]


CHAIN = chain()


def forward(degrees):
    t = np.eye(4)
    k = 0
    for name, xyz, r, axis, kind in CHAIN:
        m = np.eye(4)
        m[:3, :3] = rpy(*r)
        m[:3, 3] = xyz
        q = np.eye(4)
        if kind != "fixed":
            q[:3, :3] = about(axis, np.deg2rad(degrees[k]))
            k += 1
        t = t @ m @ q
    return t


def camera(points):
    """A 640 x 480 camera about 45 cm in front of the points, a little above them, looking at their middle."""
    centre = points.mean(axis=0)
    eye = centre + np.array([0.42, 0.05, 0.12])
    z = centre - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    r = np.vstack([x, y, z])
    k = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
    return k @ np.hstack([r, (-r @ eye)[:, None]])


def project(p, x):
    h = p @ np.append(x, 1.0)
    return h[:2] / h[2]


def marker(degrees, offset):
    t = forward(degrees)
    return t[:3, :3] @ offset + t[:3, 3]


def draw(rng, n):
    return np.array([[rng.uniform(lo, hi) for lo, hi in BOX] for _ in range(n)])


def rows_of(poses, pixels, roles):
    lines = []
    for q, px, role in zip(poses, pixels, roles):
        nums = [role] + [int(round(a * 1000)) for a in q] + [int(round(v * 1000)) for v in px]
        lines.append(" ".join(str(v) for v in nums))
    return "\n".join(lines) + "\n"


def run(tool, text, words=()):
    p = subprocess.run([tool, *words], input=text.encode(), capture_output=True, timeout=120)
    return p.returncode, p.stdout.decode()


def parse(out):
    got = {"rows": []}
    for line in out.splitlines():
        w = line.split()
        if not w:
            continue
        if w[0] == "row":
            got["rows"].append([int(v) for v in w[1:]])
        elif w[0] in ("offset", "projection", "camera", "fit", "held"):
            got[w[0]] = [int(v) for v in w[1:]]
    return got


def data(seed, n, noise, held_every=5, fit_only=None):
    rng = np.random.default_rng(seed)
    poses = draw(rng, n)
    poses = np.round(poses * 1000) / 1000
    p = camera(np.array([marker(q, TRUE_OFFSET) for q in poses]))
    pixels = np.array([project(p, marker(q, TRUE_OFFSET)) for q in poses])
    assert (pixels[:, 0] > 0).all() and (pixels[:, 0] < 640).all() and (pixels[:, 1] > 0).all() and (pixels[:, 1] < 480).all()
    seen = pixels + rng.normal(0, noise, pixels.shape) if noise else pixels.copy()
    seen = np.round(seen * 1000) / 1000
    q = np.round(poses * 1000) / 1000
    roles = [2 if (i % held_every == held_every - 1) else 1 for i in range(n)]
    if fit_only is not None:
        roles = [1 if i < fit_only else 2 for i in range(n)]
    return q, pixels, seen, roles, p


def scipy_fit(q, seen, roles):
    """The reference: a pinhole (one focal length, its centre at (320, 240), square pixels) and the offset, by least
    squares on the pixels. For each offset of a grid (5 cm about the link, 27 starts): the DLT of the markers that
    offset puts, taken apart by scipy's RQ into a start for f, R and t; then least squares over f, R (a rotation
    vector), t and the offset; and 40 more starts, cameras turned at random half a metre from the markers. The start that
    ends lowest is kept. Answers the 3 x 4 projection and the offset."""
    fit = [i for i, r in enumerate(roles) if r == 1]
    poses = [forward(q[i]) for i in fit]
    uvs = seen[fit]
    rs = np.array([t[:3, :3] for t in poses])
    ts = np.array([t[:3, 3] for t in poses])

    def dlt(o):
        a = []
        for t, (u, v) in zip(poses, uvs):
            x = np.append(t[:3, :3] @ o + t[:3, 3], 1.0)
            a.append(np.concatenate([x, np.zeros(4), -u * x]))
            a.append(np.concatenate([np.zeros(4), x, -v * x]))
        return np.linalg.svd(np.array(a))[2][-1].reshape(3, 4)

    def matrix(th):
        r = Rotation.from_rotvec(th[1:4]).as_matrix()
        k = np.array([[th[0], 0, 320.0], [0, th[0], 240.0], [0, 0, 1]])
        return k @ np.hstack([r, th[4:7, None]])

    def residual(th):
        p = matrix(th)
        x = rs @ th[7:] + ts
        h = x @ p[:, :3].T + p[:, 3]
        return (h[:, :2] / h[:, 2:3] - uvs).ravel()

    starts = []
    for dx in (-0.05, 0, 0.05):
        for dy in (-0.05, 0, 0.05):
            for dz in (-0.05, 0, 0.05):
                o0 = np.array([dx, dy, dz])
                p = dlt(o0)
                if np.linalg.det(p[:, :3]) < 0:
                    p = -p
                k, r = rq(p[:, :3])
                d = np.diag(np.sign(np.diag(k)))
                k, r = k @ d, d @ r
                t = np.linalg.solve(k, p[:, 3])
                f0 = (k[0, 0] + k[1, 1]) / (2 * k[2, 2])
                th0 = np.concatenate([[f0], Rotation.from_matrix(r).as_rotvec(), t / k[2, 2] * k[2, 2], o0])
                th0[4:7] = np.linalg.solve(k / k[2, 2], p[:, 3] / k[2, 2])
                starts.append(th0)
    # and 40 cameras looking from anywhere at the markers' middle, half a metre away, f 500
    middle = (rs @ np.zeros(3) + ts).mean(axis=0)
    for rot in Rotation.random(40, random_state=1):
        r = rot.as_matrix()
        starts.append(np.concatenate([[500.0], rot.as_rotvec(), -r @ middle + [0, 0, 0.5], np.zeros(3)]))
    best = None
    for th0 in starts:
        try:
            res = least_squares(residual, th0, method="lm", xtol=1e-15, ftol=1e-15, gtol=1e-15, max_nfev=20000)
        except ValueError:
            continue
        if best is None or res.cost < best.cost:
            best = res
    return matrix(best.x), best.x[7:]


def taken_apart(p):
    """K of a 3 x 4 projection (RQ, K[2][2] = 1, a positive diagonal)."""
    k, _ = rq(p[:, :3])
    k = k @ np.diag(np.sign(np.diag(k)))
    return k / k[2, 2]


def main():
    tool = sys.argv[1]
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(("ok   " if ok else "FAIL ") + name + ": " + detail)

    # exact
    q, truth, seen, roles, _ = data(1, 30, 0)
    code, out = run(tool, rows_of(q, seen, roles))
    g = parse(out)
    errs = [np.hypot(r[2] / 1000 - truth[r[0]][0], r[3] / 1000 - truth[r[0]][1]) for r in g["rows"] if r[1] == 2]
    off = np.array(g.get("offset", [0, 0, 0])) / 1e6
    ok = code == 0 and len(errs) == 6 and max(errs) < 0.01 and np.abs(off - TRUE_OFFSET).max() < 10e-6
    check("exact", ok, f"exit {code}, held {len(errs)}, largest {max(errs) if errs else -1:.5f} px, offset {np.round(off * 1e6).astype(int).tolist()} um")

    # minimum
    q, truth, seen, roles, _ = data(2, 14, 0, fit_only=8)
    code, out = run(tool, rows_of(q, seen, roles))
    g = parse(out)
    errs = [np.hypot(r[2] / 1000 - truth[r[0]][0], r[3] / 1000 - truth[r[0]][1]) for r in g["rows"] if r[1] == 2]
    check("minimum", code == 0 and len(errs) == 6 and max(errs) < 0.01, f"exit {code}, held {len(errs)}, largest {max(errs) if errs else -1:.5f} px")

    # noisy
    q, truth, seen, roles, _ = data(3, 40, 0.5)
    code, out = run(tool, rows_of(q, seen, roles))
    g = parse(out)
    p_ref, o_ref = scipy_fit(q, seen, roles)
    diffs = []
    for r in g["rows"]:
        if r[1] == 2:
            ref = project(p_ref, marker(q[r[0]], o_ref))
            diffs.append(np.hypot(r[2] / 1000 - ref[0], r[3] / 1000 - ref[1]))
    off = np.array(g.get("offset", [0, 0, 0])) / 1e6
    ok = code == 0 and len(diffs) == 8 and max(diffs) < 0.05 and np.abs(off - o_ref).max() < 1e-4
    check("noisy", ok, f"exit {code}, held {len(diffs)}, largest from scipy {max(diffs) if diffs else -1:.5f} px, offset from scipy {np.abs(off - o_ref).max() * 1e6:.1f} um")

    # pinhole: the projection is one focal length, its centre at (320, 240), no skew (docs/camera-reach.md D6)
    k = taken_apart(np.array(g.get("projection", [1] * 12), float).reshape(3, 4))
    ok = code == 0 and abs(k[0, 1]) < 1e-3 and abs(k[0, 0] - k[1, 1]) < 1e-3 and abs(k[0, 2] - 320) < 1e-3 and abs(k[1, 2] - 240) < 1e-3
    check("pinhole", ok, f"f {k[0, 0]:.4f} and {k[1, 1]:.4f}, skew {k[0, 1]:.6f}, centre {k[0, 2]:.4f} {k[1, 2]:.4f}")

    # report: the summary lines agree with the row lines
    rows = g["rows"]
    ok = len(rows) == 40 and [r[0] for r in rows] == list(range(40)) and [r[1] for r in rows] == roles
    for which, key in ((1, "fit"), (2, "held")):
        e = [r[4] for r in rows if r[1] == which]
        s = g.get(key, [0, 0, 0])
        ok = ok and s[0] == len(e) and abs(s[1] - np.mean(e)) <= 1 and abs(s[2] - max(e)) <= 1
    check("report", ok, f"fit {g.get('fit')}, held {g.get('held')}, rows {len(rows)}")

    # height: held at the made-up camera's own height, the fit finds that camera (docs/camera-reach.md D9)
    q, truth, seen, roles, p = data(9, 30, 0)
    k = taken_apart(p)
    eye = -np.linalg.solve(p[:, :3], p[:, 3])
    code, out = run(tool, rows_of(q, seen, roles), ["--height", str(int(round(eye[2] * 1e6)))])
    g = parse(out)
    c = np.array(g.get("camera", [0, 0, 0, 0]), float)
    off = np.array(g.get("offset", [0, 0, 0])) / 1e6
    ok = code == 0 and np.abs(c[:3] / 1e6 - eye).max() < 1e-3 and abs(c[3] / 1000 - k[0, 0]) < 1e-3 * k[0, 0] \
        and np.abs(off - TRUE_OFFSET).max() < 1e-4
    check("height", ok, f"exit {code}, centre {np.round(c[:3] / 1e3, 1).tolist()} mm against {np.round(eye * 1e3, 1).tolist()}, f {c[3] / 1000:.3f} against {k[0, 0]:.3f}")

    # height-wrong: held 2 cm low, the centre is where it was told and the rest of the camera moves to explain the rows
    code, out = run(tool, rows_of(q, seen, roles), ["--height", str(int(round((eye[2] - 0.02) * 1e6)))])
    g = parse(out)
    c = np.array(g.get("camera", [0, 0, 0, 0]), float)
    e = [r[4] for r in g["rows"]]
    free = parse(run(tool, rows_of(q, seen, roles))[1]).get("camera", [0, 0, 0, 0])
    ok = code == 0 and abs(c[2] - round((eye[2] - 0.02) * 1e6)) <= 1 and abs(free[2] - eye[2] * 1e6) < 1000 \
        and len(e) == 30 and np.mean(e) < 3000
    check("height-wrong", ok, f"exit {code}, centre z {c[2]:.0f} um (free {free[2]}), mean {np.mean(e) if e else -1:.0f} thousandths")

    # height-words: a held height that is not a whole number of 0 or more, or a word that is not --height
    good = rows_of(q, seen, roles)
    said = [run(tool, good, w) for w in (["--height", "-5"], ["--height", "52.5"], ["--height"], ["--hight", "525000"], ["525000"])]
    check("height-words", all(c == 2 and o.strip() == "refused shape" for c, o in said), f"{[(c, o.strip()[:20]) for c, o in said]}")

    # too-few
    q, truth, seen, roles, _ = data(4, 12, 0, fit_only=7)
    code, out = run(tool, rows_of(q, seen, roles))
    check("too-few", code == 1 and out.strip() == "refused rows 7", f"exit {code}, {out.strip()!r}")

    # alike
    q, truth, seen, roles, _ = data(5, 20, 0)
    q[:] = q[0]
    seen[:] = seen[0]
    code, out = run(tool, rows_of(q, seen, roles))
    check("alike", code == 1 and out.strip() == "refused alike", f"exit {code}, {out.strip()[:60]!r}")

    # one-joint: the markers turn about one axis, on one plane, which does not fix a projection
    q, truth, seen, roles, p = data(8, 20, 0)
    q[:, 1:] = q[0, 1:]
    seen = np.array([project(p, marker(x, TRUE_OFFSET)) for x in q])
    code, out = run(tool, rows_of(q, seen, roles))
    check("one-joint", code == 1 and out.strip() == "refused alike", f"exit {code}, {out.strip()[:60]!r}")

    q, truth, seen, roles, _ = data(6, 20, 0)
    good = rows_of(q, seen, roles)
    code, out = run(tool, good.replace(" ", ". ", 1))
    check("token", code == 2 and out.strip() == "refused shape", f"exit {code}, {out.strip()[:60]!r}")
    code, out = run(tool, good.rsplit(" ", 1)[0] + "\n")
    check("short", code == 2 and out.strip() == "refused shape", f"exit {code}, {out.strip()[:60]!r}")
    code, out = run(tool, "3" + good[1:])
    check("role", code == 2 and out.strip() == "refused shape", f"exit {code}, {out.strip()[:60]!r}")
    q, truth, seen, roles, _ = data(7, 201, 0)
    code, out = run(tool, rows_of(q, seen, roles))
    check("too-many", code == 2 and out.strip() == "refused shape", f"exit {code}, {out.strip()[:60]!r}")

    sys.exit(results.count(False))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""spot (tools/spot.cho) against numpy, on pictures made here (cancho-os docs/camera-reach.md, C1).

    python3 tests/spot_check.py build/spot

Each check makes a YUYV picture, runs spot on it, and compares the line with the one numpy's tally gives: the count,
the centre in thousandths of a pixel (rounded halves up), and the bounds. No real picture is used. One line a check,
`ok` or `FAIL`, and the exit status is the number of failures.
"""

import subprocess
import sys

import numpy as np


def yuyv(y, u, v):
    """A picture of h x w: y is h x w, u and v h x w/2 (a pair of pixels shares them). Bytes Y0 U Y1 V."""
    h, w = y.shape
    out = np.zeros((h, w * 2), dtype=np.uint8)
    out[:, 0::4] = y[:, 0::2]
    out[:, 1::4] = u
    out[:, 2::4] = y[:, 1::2]
    out[:, 3::4] = v
    return out.tobytes()


def expected(y, u, v, box, least, part=None):
    uu = np.repeat(u, 2, axis=1)
    vv = np.repeat(v, 2, axis=1)
    m = (y >= box[0]) & (y <= box[1]) & (uu >= box[2]) & (uu <= box[3]) & (vv >= box[4]) & (vv <= box[5])
    if part:
        inside = np.zeros_like(m)
        inside[part[2] : part[3] + 1, part[0] : part[1] + 1] = True
        m &= inside
    ys, xs = np.nonzero(m)
    n = len(xs)
    if n < least:
        return "none %d" % n
    def centre(s):
        return (s * 2000 + n) // (n * 2)
    return "spot %d %d %d %d %d %d %d" % (n, centre(int(xs.sum())), centre(int(ys.sum())), xs.min(), xs.max(), ys.min(), ys.max())


def run(spot, data, w, h, box, least, part=None):
    args = [spot, str(w), str(h)] + [str(b) for b in box] + [str(least)] + [str(p) for p in part or ()]
    done = subprocess.run(args, input=data, capture_output=True)
    return done.stdout.decode().strip(), done.returncode


def background(h, w, rng):
    y = rng.integers(30, 200, (h, w), dtype=np.int64)
    u = rng.integers(100, 140, (h, w // 2), dtype=np.int64)
    v = rng.integers(100, 140, (h, w // 2), dtype=np.int64)
    return y, u, v


PINK = (40, 220, 120, 145, 165, 255)


def main():
    spot = sys.argv[1]
    rng = np.random.default_rng(7)
    failures = 0

    def check(name, y, u, v, box, least=1, data=None, want=None, status=0, part=None):
        nonlocal failures
        h, w = y.shape
        if data is None:
            data = yuyv(y.astype(np.uint8), u.astype(np.uint8), v.astype(np.uint8))
        if want is None:
            want = expected(y, u, v, box, least, part)
        got, code = run(spot, data, w, h, box, least, part)
        good = got == want and code == status
        print("%s %s: %s%s" % ("ok" if good else "FAIL", name, got, "" if good else "  (wanted %s, status %d)" % (want, code)))
        failures += 0 if good else 1

    # A blob of pink on a background with no pink.
    y, u, v = background(480, 640, rng)
    u[80:105, 230:246] = 133
    v[80:105, 230:246] = 174
    check("a blob", y, u, v, PINK)

    # Two blobs: the centre is between them, the bounds span both.
    y2, u2, v2 = y.copy(), u.copy(), v.copy()
    u2[300:310, 40:50] = 130
    v2[300:310, 40:50] = 200
    check("two blobs", y2, u2, v2, PINK)

    # No pink at all.
    yn, un, vn = background(480, 640, rng)
    check("none", yn, un, vn, PINK)

    # A blob on the picture's border: the first row, last column, and the last row.
    yb, ub, vb = background(240, 320, rng)
    ub[0:3, 150:160] = 130
    vb[0:3, 150:160] = 180
    ub[200:240, 155:160] = 130
    vb[200:240, 155:160] = 180
    check("a blob at the border", yb, ub, vb, PINK)

    # Bounds are included: a pixel exactly on each bound counts, one past it does not.
    ye = np.full((2, 4), 40, dtype=np.int64)
    ue = np.array([[120, 145], [119, 146]], dtype=np.int64)
    ve = np.array([[165, 255], [165, 164]], dtype=np.int64)
    ye[1, 0] = 39
    check("the bounds included", ye, ue, ve, PINK)

    # The two pixels of a pair share U and V, but each has its own Y: only the second is bright enough.
    yp = np.array([[10, 100, 10, 10]], dtype=np.int64)
    up = np.array([[130, 100]], dtype=np.int64)
    vp = np.array([[200, 100]], dtype=np.int64)
    check("one pixel of a pair", yp, up, vp, PINK)

    # Fewer than least: none, with the count.
    ys_, us_, vs_ = background(120, 160, rng)
    us_[10:12, 10:13] = 130
    vs_[10:12, 10:13] = 180
    check("fewer than least", ys_, us_, vs_, PINK, least=20)

    # Every pixel: a box that takes everything.
    yf, uf, vf = background(48, 64, rng)
    check("every pixel", yf, uf, vf, (0, 255, 0, 255, 0, 255))

    # Random pictures and random boxes, three seeds.
    for seed in (1, 2, 3):
        r = np.random.default_rng(seed)
        yr = r.integers(0, 256, (60, 80), dtype=np.int64)
        ur = r.integers(0, 256, (60, 40), dtype=np.int64)
        vr = r.integers(0, 256, (60, 40), dtype=np.int64)
        lo = r.integers(0, 128, 3)
        box = (int(lo[0]), int(lo[0]) + 127, int(lo[1]), int(lo[1]) + 127, int(lo[2]), int(lo[2]) + 127)
        check("random %d" % seed, yr, ur, vr, box)

    # A part of the picture: one blob of the two; random parts, odd columns too; a part turned round is refused.
    check("a part", y2, u2, v2, PINK, part=(200, 300, 60, 120))
    for seed in (4, 5):
        r = np.random.default_rng(seed)
        yr, ur, vr = r.integers(0, 256, (60, 80), dtype=np.int64), r.integers(0, 256, (60, 40), dtype=np.int64), r.integers(0, 256, (60, 40), dtype=np.int64)
        a, b = sorted(r.integers(0, 80, 2).tolist()), sorted(r.integers(0, 60, 2).tolist())
        check("a random part %d" % seed, yr, ur, vr, (20, 230, 30, 220, 30, 220), part=(a[0], a[1], b[0], b[1]))
    check("a part turned round", y2, u2, v2, PINK, part=(300, 200, 60, 120), status=2,
          want="spot: the part of the picture is <xlo> <xhi> <top> <bottom>, each low one no more than its high one")

    # A picture one byte short, and one byte long: refused, status 1.
    data = yuyv(y.astype(np.uint8), u.astype(np.uint8), v.astype(np.uint8))
    check("one byte short", y, u, v, PINK, data=data[:-1], want="refused %d %d" % (len(data) - 1, len(data)), status=1)
    check("one byte long", y, u, v, PINK, data=data + b"\0", want="refused %d %d" % (len(data) + 1, len(data)), status=1)

    sys.exit(failures)


if __name__ == "__main__":
    main()

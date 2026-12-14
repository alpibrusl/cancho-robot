#!/usr/bin/env python3
"""poses against what a calibration walk must be (cancho-os docs/camera-reach.md, section 8).

Checks (one `ok`/`FAIL` line each; the exit status is the number of failures), over twenty seeds from round 5's
rest pose and box:
  steps       every step at most 4 degrees from the one before in every joint (the first from where the arm is)
  looks       exactly `count` looks, numbered 0 to count - 1, each at a pose inside the box
  back        the last step is where the arm began, and nothing follows it
  shape       only `step` lines of five whole numbers and `look` lines
  same        the same arguments give the same bytes; another seed gives other bytes
  spread      over the twenty seeds, every joint's looks reach both thirds of its box's ends
  workspace   every step of the twenty walks, and of seed 7 from where the arm was on 2026-12-10, keeps the gripper
              9 mm or more inside the safety core's workspace bound (x 0.05..0.45, y -0.35..0.35, z -0.30..0.50 m,
              forward kinematics from the URDF, tests/fitcam_check.py's)
  basket      round 6's box over the basket (cancho-os docs/rounds.md, D3), seeds 9 to 11 from rest, 30 looks each:
              every corner of the box between two steps (the joints do not move together) leaves the arm clear of the tower
              and the tray at the left mount by the safety core's margin
              (tests/basket_check.py's capsules, which share no code with safety.cho)
  way         `poses way <from> <to>`: 300 moves of a carry (the arm low over the tray, the base anywhere, 4 degrees
              apart at most) are `clear` or `refused` as numpy's capsules and the workspace bound say, every pose
              between counted; those within 0.2 mm of a bound are left out
  way refused two poses 5 degrees apart, nine numbers, a word that is not one: exit 2 and no verdict
  outside     a box of one pose whose gripper is over the base: exit 3 and no step
  refused     a count of 0, a count of 101, a box whose least is over its most, a word that is not a number, and
              too few arguments: exit 2 and no step

Usage:  python3 tests/poses_check.py build/poses
"""
import itertools
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fitcam_check import forward  # noqa: E402
from basket_check import clearance  # noqa: E402

REST = [4, -101, 96, -95, 8]
BOX = [-3, 18, -102, -80, 75, 97, -95, -74, -20, 40]
BASKET = [9, 30, -92, -54, 0, 66, 75, 100, -20, 40]
BOUND = [(0.05, 0.45), (-0.35, 0.35), (-0.30, 0.50)]


def room(q):
    """How far the gripper at angles q is inside the workspace bound, in metres (negative: outside)."""
    p = forward(q)[:3, 3]
    return min(min(p[i] - lo, hi - p[i]) for i, (lo, hi) in enumerate(BOUND))


def run(tool, args):
    p = subprocess.run([tool] + [str(a) for a in args], capture_output=True, timeout=60)
    return p.returncode, p.stdout.decode()


def main():
    tool = sys.argv[1]
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(("ok   " if ok else "FAIL ") + name + ": " + detail)

    steps_ok = looks_ok = back_ok = shape_ok = True
    least_room = 1.0
    biggest = 0
    seen = [[] for _ in range(5)]
    for seed in range(20):
        count = 5 + seed
        code, out = run(tool, [seed, count] + REST + BOX)
        at = list(REST)
        looks = []
        last = None
        for line in out.splitlines():
            w = line.split()
            if w and w[0] == "step" and len(w) == 6 and all(x.lstrip("-").isdigit() for x in w[1:]):
                q = [int(x) for x in w[1:]]
                biggest = max(biggest, max(abs(a - b) for a, b in zip(q, at)))
                if max(abs(a - b) for a, b in zip(q, at)) > 4:
                    steps_ok = False
                at = q
                least_room = min(least_room, room(q))
                last = "step"
            elif w and w[0] == "look" and len(w) == 2 and w[1].isdigit():
                looks.append(int(w[1]))
                inside = all(BOX[2 * k] <= at[k] <= BOX[2 * k + 1] for k in range(5))
                looks_ok = looks_ok and inside
                for k in range(5):
                    seen[k].append(at[k])
                last = "look"
            else:
                shape_ok = False
        looks_ok = looks_ok and looks == list(range(count)) and code == 0
        back_ok = back_ok and at == REST and last == "step"
    check("steps", steps_ok, f"largest move in one step {biggest} degrees")
    check("looks", looks_ok, "every look inside the box, numbered in order")
    check("back", back_ok, "each walk ends where it began")
    check("shape", shape_ok, "only step and look lines")

    a = run(tool, [7, 10] + REST + BOX)
    b = run(tool, [7, 10] + REST + BOX)
    c = run(tool, [8, 10] + REST + BOX)
    check("same", a == b and a[1] != c[1], "seed 7 twice the same, seed 8 other")

    spread = True
    for k in range(5):
        lo, hi = BOX[2 * k], BOX[2 * k + 1]
        third = (hi - lo) / 3
        if not (min(seen[k]) < lo + third and max(seen[k]) > hi - third):
            spread = False
    check("spread", spread, " ".join(f"{min(s)}..{max(s)}" for s in seen))

    code, out = run(tool, [7, 30, 6, -100, 93, -85, -7] + BOX)
    for line in out.splitlines():
        w = line.split()
        if w[0] == "step":
            least_room = min(least_room, room([int(x) for x in w[1:]]))
    check("workspace", code == 0 and least_room >= 0.009, f"the gripper at least {least_room * 1000:.1f} mm inside")

    gaps = []
    walked = True
    for seed in (9, 10, 11):
        code, out = run(tool, [seed, 30] + REST + BASKET)
        walked = walked and code == 0 and out.count("look ") == 30
        at = list(REST)
        for line in out.splitlines():
            if line.startswith("step "):
                q = [int(x) for x in line.split()[1:]]
                # every corner of the box between two steps: the joints do not move together
                gaps.append(min(clearance(list(p)) for p in itertools.product(*[sorted({a, b}) for a, b in zip(at, q)])))
                at = q
    hits = sum(1 for g in gaps if g < -1e-4)
    check("basket", walked and hits == 0, f"{len(gaps)} steps, {hits} hit the tower or the tray, the least gap {min(gaps) * 1000:.1f} mm over the margin")

    # `poses way`: one move judged as numpy judges it, on poses of a carry (the arm low over the tray, the base anywhere)
    import numpy as np
    rng = np.random.default_rng(5)
    same = near = clear = 0
    wrong = []
    for _ in range(300):
        a = [int(rng.integers(-40, 50)), int(rng.integers(-36, -26)), int(rng.integers(34, 54)), int(rng.integers(80, 104)), 0]
        b = [a[0] + int(rng.integers(-4, 5))] + a[1:]
        gap = min(clearance(list(p)) for p in itertools.product(*[sorted(set(range(min(x, y), max(x, y) + 1, 2)) | {x, y}) for x, y in zip(a, b)]))
        fits = min(room(a), room(b)) - 0.01
        if abs(gap) < 2e-4 or abs(fits) < 2e-4:
            near += 1
            continue
        code, out = run(tool, ["way"] + a + b)
        want = gap > 0 and fits > 0
        clear += want
        if (code, out.strip()) == ((0, "clear") if want else (3, "refused")):
            same += 1
        else:
            wrong.append((a, b, code))
    check("way", not wrong and clear > 50 and same - clear > 30, f"{same} moves as numpy judges them, {clear} clear, {near} too near a bound to say{', first wrong ' + str(wrong[0]) if wrong else ''}")
    far = [run(tool, ["way"] + REST + [REST[0] + 5] + REST[1:]), run(tool, ["way"] + REST + REST[:4]), run(tool, ["way"] + REST + REST[:4] + ["x"])]
    check("way refused", all(c == 2 and "clear" not in o.split() for c, o in far), " ".join(str(c) for c, _ in far))

    code, out = run(tool, [1, 5] + REST + [5, 5, -95, -95, 78, 78, -93, -93, 15, 15])
    check("outside", code == 3 and "step" not in out, f"exit {code}")

    bad = [
        [1, 0] + REST + BOX,
        [1, 101] + REST + BOX,
        [1, 5] + REST + [18, -3] + BOX[2:],
        [1, "x"] + REST + BOX,
        [1, 5] + REST + BOX[:9],
    ]
    refused = []
    for args in bad:
        code, out = run(tool, args)
        refused.append(code == 2 and "step" not in out)
    check("refused", all(refused), " ".join("yes" if r else "NO" for r in refused))

    sys.exit(results.count(False))


if __name__ == "__main__":
    main()

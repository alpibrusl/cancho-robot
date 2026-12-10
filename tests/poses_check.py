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
  refused     a count of 0, a count of 101, a box whose least is over its most, a word that is not a number, and
              too few arguments: exit 2 and no step

Usage:  python3 tests/poses_check.py build/poses
"""
import subprocess
import sys

REST = [4, -101, 96, -95, 8]
BOX = [-3, 18, -102, -80, 75, 97, -95, -74, -20, 40]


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

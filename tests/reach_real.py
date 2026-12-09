#!/usr/bin/env python3
"""The simulator against the real arm on reaches (docs/sim.md, section 8): an episode cancho-os's EPISODE.ELF wrote
for a plan of reaches, and the file of its targets (cancho-rl's scripts/c1_reach_plan.py writes both). For each
target, at the cycle its requests end: how far the real gripper is from it, how far the simulator's is when given the
same plan from the episode's first reading, and how far the two are apart.

    python3 tests/reach_real.py <build/sim_driver> <episode> <targets> [--model "25 numbers"]

The gripper is `kinematics.forward` of the readings (`sim_driver where`). Prints a line a target and a last line

    mean real <mm> sim <mm> apart <mm> within_1cm <k> of <n>

and ends 0, or 1 if the episode ended before a target's cycle.
"""
import math, subprocess, sys

args = [x for x in sys.argv[1:]]
model = []
if "--model" in args:
    k = args.index("--model"); model = args[k + 1].split(); del args[k:k + 2]
if len(args) != 3:
    print(__doc__); sys.exit(2)
driver, ep, tg = args


def ask(lines):
    pre = ["model " + " ".join(model)] if model else []
    out = subprocess.run([driver], input="\n".join(pre + lines) + "\n", capture_output=True, text=True, check=True)
    return out.stdout.splitlines()[len(pre):]


rows = [w for w in (line.split() for line in open(ep)) if len(w) > 13 and w[6] == "cycle"]
# a row: <request index> <five degrees asked> cycle <ms> <five ticks read> <rule> ...
reads = [[int(x) for x in r[8:13]] for r in rows]
asked = [[int(x) * 1000 for x in r[1:6]] for r in rows]
sim = [[int(x) for x in o.split()[2:7]] for o in ask(["reset " + " ".join(map(str, reads[0]))] +
                                                    ["step " + " ".join(map(str, q)) for q in asked])[1:]]


def where(ticks):
    return [int(x) / 1e6 for x in ask(["where " + " ".join(map(str, ticks))])[0].split()]


print("target  cycle  real_mm  sim_mm  apart_mm")
got = []
for line in open(tg):
    i, mark, x, y, z, _ = [int(v) for v in line.split()]
    t = [x / 1e6, y / 1e6, z / 1e6]
    # rows 0 to mark - 1 asked up to this target's last request; row `mark` reads what it left, and the simulator's
    # step `mark` reads its own position at the same cycle
    if mark >= len(rows):
        print("target %d: the episode ended before cycle %d" % (i, mark)); sys.exit(1)
    rp, sp = where(reads[mark]), where(sim[mark])
    got.append((math.dist(rp, t), math.dist(sp, t), math.dist(rp, sp)))
    print("%6d %6d %8.1f %7.1f %9.1f" % (i, mark, got[-1][0] * 1000, got[-1][1] * 1000, got[-1][2] * 1000))
m = [sum(g[k] for g in got) / len(got) * 1000 for k in range(3)]
print("mean real %.1f sim %.1f apart %.1f within_1cm %d of %d" % (m[0], m[1], m[2], sum(g[0] < 0.01 for g in got), len(got)))

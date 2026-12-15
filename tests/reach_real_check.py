#!/usr/bin/env python3
"""`reach_real` (tools/reach_real.cho) held against tests/reach_real.py, the same scorer in Python behind `sim_driver`
(docs/sim.md, section 8). The episodes are made here: an arm that is `sim_driver` with a model moved from the
source's walks whole-degree requests inside stage 0's box, and each target is a point near where it was read.

    python3 tests/reach_real_check.py build/reach_real build/sim_driver

Every output and exit status must be the Python's, byte for byte; an episode scored with the model that made it has
the simulator on the arm (apart 0.0); and what is not an episode, a target or a model is refused.
"""
import os, random, subprocess, sys, tempfile

tool, driver = sys.argv[1:3]
here = os.path.dirname(os.path.abspath(__file__))
bad = 0
LEAST = [-3, -102, 75, -95, -20]; MOST = [18, -80, 97, -74, 40]
REST = [4, -101, 96, -95, 8]; REST_TICKS = [1966, 443, 3034, 973, 2142]
MOVED = "3 3 16 6 -6 2 5 24 3 3 1 4 20 0 0 3 4 12 3 0 3 3 20 10 6"


def check(what, ok):
    global bad
    print(("ok   " if ok else "FAIL ") + what)
    bad += 0 if ok else 1


def ask(lines):
    out = subprocess.run([driver], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return out.stdout.splitlines()


def episode(seed, d, tabs=True):
    """an episode of six reaches and its targets, as cancho-os and cancho-rl write them"""
    rng = random.Random(seed)
    asked = [list(REST)] * 5; marks = []
    for _ in range(6):
        goal = [rng.randint(LEAST[j], MOST[j]) for j in range(5)]
        while asked[-1] != goal:
            asked.append([a + max(-4, min(4, g - a)) for a, g in zip(asked[-1], goal)])
        asked += [goal] * rng.randint(3, 12)
        marks.append(len(asked) - 1)
        asked += [goal] * 2
    out = ask(["model " + MOVED, "reset " + " ".join(map(str, REST_TICKS))] +
              ["step " + " ".join(str(a * 1000) for a in q) for q in asked])[2:]
    reads = [o.split()[2:7] for o in out]
    ep = os.path.join(d, "e%d.EP" % seed); tg = os.path.join(d, "e%d.targets" % seed)
    with open(ep, "w") as f:
        f.write("reach 1 weights A.TXT targets T.TXT count 6\nspans 771 3065 428 2752 836 3053 896 3206 448 3648\nrest 4 -101 96 -95 8\n")
        for k, (q, r) in enumerate(zip(asked, reads)):
            # the goals written are not the readings; an episode in three is cut to a row's fewest words, fourteen
            goals = " " + " ".join(str(int(x) + 7) for x in r) if seed % 3 else ""
            f.write("%d %s cycle %d %s ok%s\n" % (sum(k > m for m in marks), " ".join(map(str, q)), 1000 + 50 * k, " ".join(r), goals))
        f.write("0 4 -101 96 -95 8 cycle 99 1 2 3 4 5\n")      # thirteen words: not a row
        f.write("end plan-end\n")
    at = [[int(x) for x in o.split()] for o in ask(["where " + " ".join(reads[m]) for m in marks])]
    with open(tg, "w") as f:
        for i, (m, p) in enumerate(zip(marks, at)):
            row = [i, m] + [c + rng.randint(-12000, 12000) for c in p] + [rng.randint(0, 9000)]
            f.write(("\t" if tabs else " ").join(map(str, row)) + "\n")
    return ep, tg, len(asked)


def both(args):
    a = subprocess.run([sys.executable, os.path.join(here, "reach_real.py"), driver] + args, capture_output=True, text=True)
    b = subprocess.run([tool] + args, capture_output=True, text=True)
    return a, b


with tempfile.TemporaryDirectory() as d:
    made = [episode(seed, d, tabs=seed % 2 == 0) for seed in range(1, 13)]
    for name, more in (("the source's model", []), ("another model", ["--model", "2 5 32 3 3 2 4 20 4 0 4 3 16 6 -3 2 4 20 4 0 1 6 40 0 9"])):
        same = True; lines = 0
        for ep, tg, _ in made:
            a, b = both([ep, tg] + more)
            same = same and a.returncode == 0 and b.returncode == 0 and a.stdout == b.stdout
            lines += b.stdout.count("\n")
        check("twelve episodes of six reaches, %s: the Python's output" % name, same and lines == 12 * 8)
    ep, tg, n = made[0]
    b = subprocess.run([tool, ep, tg, "--model", MOVED], capture_output=True, text=True)
    rows = [l.split() for l in b.stdout.splitlines()[1:7]]
    check("scored with the model that made it, the simulator is on the arm", len(rows) == 6 and all(r[4] == "0.0" and r[2] == r[3] for r in rows))
    b0 = subprocess.run([tool, ep, tg], capture_output=True, text=True)
    check("and with the source's it is not", any(l.split()[4] != "0.0" for l in b0.stdout.splitlines()[1:7]))
    short = os.path.join(d, "short.targets")
    open(short, "w").write(open(tg).read() + "6\t%d\t100000\t0\t300000\t0\n" % n)
    a, b = both([ep, short])
    check("a target after the episode's end: status 1 and the Python's lines", a.returncode == 1 and b.returncode == 1 and a.stdout == b.stdout)
    last = os.path.join(d, "last.targets")
    open(last, "w").write("0\t%d\t100000\t0\t300000\t0\n" % (n - 1))
    a, b = both([ep, last])
    check("a target at the last cycle is scored", a.returncode == 0 and b.returncode == 0 and a.stdout == b.stdout)

    def refused(args):
        return subprocess.run([tool] + args, capture_output=True, text=True).returncode == 2
    five = os.path.join(d, "five.targets"); open(five, "w").write("0 10 100000 0 300000\n")
    seven = os.path.join(d, "seven.targets"); open(seven, "w").write("0 10 100000 0 300000 0 0\n")
    word = os.path.join(d, "word.targets"); open(word, "w").write("0 10 100000 zero 300000 0\n")
    empty = os.path.join(d, "empty.EP"); open(empty, "w").write("rest 4 -101 96 -95 8\n")
    check("refused: a line of five numbers, one of seven, a word, an episode without rows, a file that is not there, a model of 24, no arguments",
          refused([ep, five]) and refused([ep, seven]) and refused([ep, word]) and refused([empty, tg]) and refused([ep, os.path.join(d, "none")])
          and refused([ep, tg, "--model", MOVED[:-2]]) and refused([]))
print("%d failed" % bad)
sys.exit(1 if bad else 0)

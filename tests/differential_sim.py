#!/usr/bin/env python3
"""The judge of `src/sim.cho` (docs/sim.md): the simulator's cycle against arithmetic written here, and, when
episodes of a real arm are given, against what cancho-os wrote and the arm did.

    python3 tests/differential_sim.py <build/sim_driver> [<episode file>...]

It shares no code with what it judges. What it does not judge is `safety.approve`, which has its own differential
(tests/differential_safety.py): the goals a cycle wrote are taken from the driver, and every position read after
them must follow by this file's own arithmetic.

An episode is a file cancho-os's `EPISODE.ELF` wrote on a board (cancho-os docs/episode.md). With one or more:
every row's goals must be the simulator's `goal` for the same reading and request, tick for tick, and the plan run
again in the simulator from the episode's first reading is held against the arm's readings one second after each
change of a goal: `ok` when every joint is under half of the at-once error, a `not` line (and no failure: it is a
measure, and stage 0 itself does not pass near the rest pose) when one is not.

Prints one `ok` line a check and ends 0, or says what failed and ends 1.
"""

import random
import subprocess
import sys

SPANS = [771, 3065, 428, 2752, 836, 3053, 896, 3206, 448, 3648]
LEFT = [(3, 4, 12, 3, 0), (3, 3, 12, 3, -3), (3, 4, 12, 10, 12), (3, 2, 16, 3, 0), (3, 2, 16, 6, 0)]
RULES = {0: "ok", 1: "limit.joint", 2: "limit.workspace", 3: "ik.jump", 4: "collision.tower", 5: "collision.tray",
         6: "collision.other", 7: "deadman"}
AHEAD = 20
checks = 0


def ok(text):
    global checks
    checks += 1
    print("ok", text)


def fail(text):
    print("FAILED:", text)
    sys.exit(1)


def ask(driver, lines):
    out = subprocess.run([driver], input="".join(line + "\n" for line in lines), capture_output=True, text=True)
    if out.returncode != 0:
        fail("the driver ended %d" % out.returncode)
    answers = out.stdout.splitlines()
    if len(answers) != len(lines):
        fail("%d answers to %d lines" % (len(answers), len(lines)))
    return answers


def ticks_of(joint, degrees):
    return int(degrees * 4095 / 360 + (SPANS[joint * 2] + SPANS[joint * 2 + 1]) / 2)


def moved(x, goal, k, v, b, o):
    """One cycle of one joint, in quarter ticks."""
    e = (goal + o) * 4 - x
    size = abs(e)
    if size <= b * 4:
        return x
    step = min(k * (size - b * 4) // 4, v * 4)
    return x + step if e > 0 else x - step


def follow(model, start, rows):
    """The readings an arm of `model` gives, standing still at `start`, for the goals each row of `rows` wrote."""
    x = [t * 4 for t in start]
    past = [[start[j] - model[j][4] for j in range(5)]]
    reads = []
    for goals in rows:
        reads.append([(v + 2) // 4 for v in x])
        past.append(goals)
        for j in range(5):
            d, k, v, b, o = model[j]
            asked = past[-d] if d <= len(past) else past[0]
            x[j] = moved(x[j], asked[j], k, v, b, o)
    return reads


def walk(rng, cycles):
    """Requests in a box in front of the arm that the tower leaves alone: thousandths of a degree."""
    centre = [10, -40, 40, 0, 0]
    at = list(centre)
    out = []
    while len(out) < cycles:
        j = rng.randrange(5)
        at[j] = max(centre[j] - 12, min(centre[j] + 12, at[j] + rng.choice([-8, -5, -3, -1, 1, 3, 5, 8])))
        out += [list(at)] * rng.choice([4, 10, 20, 30])
    return centre, out[:cycles]


def model_checks(driver):
    rng = random.Random(8)
    cases = [LEFT]
    for _ in range(39):
        cases.append([(rng.randint(1, 5), rng.randint(0, 6), rng.choice([0, 4, 8, 16, 60]), rng.randint(0, 12),
                       rng.randint(-24, 24)) for _ in range(5)])
    changes = 0
    furthest = 0
    for n, model in enumerate(cases):
        centre, requests = walk(rng, 300)
        start = [ticks_of(j, centre[j]) + rng.randint(-20, 20) for j in range(5)]
        lines = ["model " + " ".join(str(v) for joint in model for v in joint),
                 "reset " + " ".join(str(t) for t in start)]
        lines += ["step " + " ".join(str(d * 1000) for d in r) for r in requests]
        answers = ask(driver, lines)
        if answers[0] != "ok" or answers[1] != "ok":
            fail("model %d was not taken: %s %s" % (n, answers[0], answers[1]))
        rows = [[int(w) for w in a.split()] for a in answers[2:]]
        goals = [r[7:12] for r in rows]
        expected = follow(model, start, goals)
        for i, r in enumerate(rows):
            if r[2:7] != expected[i]:
                fail("model %d cycle %d: read %s, this file says %s" % (n, i, r[2:7], expected[i]))
            if r[0] != 0 and i > 0 and goals[i] != goals[i - 1]:
                fail("model %d cycle %d: refused, and the goals changed" % (n, i))
            if i > 0 and goals[i] != goals[i - 1]:
                changes += 1
            furthest = max(furthest, max(abs(r[2 + j] - start[j]) for j in range(5)))
    ok("40 models, 300 cycles each: every reading follows from the goals written, by this file's arithmetic")
    if changes < 2000 or furthest < 100:
        fail("the arms hardly moved (%d changes of a goal, %d ticks at most): the check above says little" % (changes, furthest))
    ok("and the arms moved: %d changes of a goal, %d ticks at the furthest" % (changes, furthest))


def refusal_checks(driver):
    centre = [10, -40, 40, 0, 0]
    start = [ticks_of(j, centre[j]) for j in range(5)]
    near = "step " + " ".join(str(d * 1000) for d in [14, -40, 40, 0, 0])
    far = "step " + " ".join(str(d * 1000) for d in [170, -40, 40, 0, 0])
    lines = ["reset " + " ".join(str(t) for t in start)] + [near] * 3 + [far] * 6
    rows = [[int(w) for w in a.split()] for a in ask(driver, lines)[1:]]
    if [r[0] for r in rows] != [0, 0, 0, 1, 1, 1, 1, 1, 1] or rows[3][1] != 0:
        fail("a request past joint 1's span: rules %s, joint %d" % ([r[0] for r in rows], rows[3][1]))
    if any(r[7:12] != rows[2][7:12] for r in rows[3:]):
        fail("a refused request changed the goals the servos hold")
    ok("a request past a joint's span is limit.joint for that joint, and the goals stay what they were")
    if rows[8][2] == rows[3][2]:
        fail("the arm stopped at the cycle of the refusal: it should go on to the goal it has")
    ok("and the arm goes on to the goal it was last given")
    still = ["reset " + " ".join(str(t) for t in start)] + ["step " + " ".join(str(d * 1000) for d in centre)] * 200
    rows = [[int(w) for w in a.split()] for a in ask(driver, still)[1:]]
    drift = max(abs(r[2 + j] - start[j]) for r in rows for j in range(5))
    if drift > 16:
        fail("asked to stay, the arm went %d ticks" % drift)
    ok("asked for where it is for ten seconds, the arm stays within %d ticks" % drift)
    for bad in ["0 4 12 3 0", "6 4 12 3 0", "3 -1 12 3 0", "3 4 -1 3 0", "3 4 12 -1 0"]:
        answer = ask(driver, ["model " + " ".join([bad] + ["3 4 12 3 0"] * 4)])
        if answer != ["bad"]:
            fail("the model %s was taken" % bad)
    ok("a model with no delay, a delay of six cycles or a negative number is refused")
    rng = random.Random(3)
    _, requests = walk(rng, 200)
    lines = ["reset " + " ".join(str(t) for t in start)] + ["step " + " ".join(str(d * 1000) for d in r) for r in requests]
    if ask(driver, lines) != ask(driver, lines):
        fail("the same lines gave other answers")
    ok("the same lines give the same answers")


def episode(path):
    rows = []
    for line in open(path):
        w = line.split()
        if len(w) > 8 and w[6] == "cycle":
            row = {"request": [int(v) for v in w[1:6]], "read": [int(v) for v in w[8:13]], "said": w[13]}
            if w[13] == "ok":
                row["goal"] = [int(v) for v in w[14:19]]
            else:
                row["rule"] = w[14]
                row["joint"] = int(w[15])
            rows.append(row)
    return rows


def episode_checks(driver, path):
    rows = episode(path)
    name = path.split("/")[-1]
    lines = ["goal %s %s" % (" ".join(str(t) for t in r["read"]), " ".join(str(d * 1000) for d in r["request"]))
             for r in rows]
    answers = [[int(w) for w in a.split()] for a in ask(driver, lines)]
    refused = 0
    for i, (r, a) in enumerate(zip(rows, answers)):
        if r["said"] == "ok":
            if a[0] != 0 or a[2:7] != r["goal"]:
                fail("%s row %d: the board wrote %s, the simulator %s %s" % (name, i + 1, r["goal"], RULES.get(a[0]), a[2:7]))
        else:
            refused += 1
            if RULES.get(a[0]) != r["rule"]:
                fail("%s row %d: the board refused with %s, the simulator said %s" % (name, i + 1, r["rule"], RULES.get(a[0])))
    ok("%s: %d rows, the goals the board wrote are the simulator's, tick for tick (%d refusals, the same rule)" % (name, len(rows), refused))

    # the plan again, in the simulator alone, from the first reading
    lines = ["reset " + " ".join(str(t) for t in rows[0]["read"])]
    lines += ["step " + " ".join(str(d * 1000) for d in r["request"]) for r in rows]
    sim = [[int(w) for w in a.split()] for a in ask(driver, lines)[1:]]
    last = None
    goals = []
    for r in rows:
        last = r.get("goal", last)
        goals.append(last)
    report = []
    for j in range(5):
        ours = at_once = windows = 0
        for i in range(3, len(rows) - AHEAD):
            if goals[i] is None or goals[i - 1] is None or goals[i][j] == goals[i - 1][j]:
                continue
            real = rows[i + AHEAD - 1]["read"][j]
            ours += abs(sim[i + AHEAD - 1][2 + j] - real)
            at_once += abs(goals[i + AHEAD - 2][j] - real)
            windows += 1
        report.append((windows, ours, at_once))
    return name, len(rows), report


def main():
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        return 2
    driver = args[0]
    model_checks(driver)
    refusal_checks(driver)
    for path in args[1:]:
        name, n, report = episode_checks(driver, path)
        worst = 0.0
        for j, (windows, ours, at_once) in enumerate(report):
            ratio = ours / at_once if at_once else 0.0
            worst = max(worst, ratio)
            print("   %s joint %d: %d windows, the simulator %.1f ticks off a second on, at-once %.1f, ratio %.2f"
                  % (name, j + 1, windows, ours / max(windows, 1), at_once / max(windows, 1), ratio))
        if n >= 1000:
            if worst >= 0.5:
                print("not %s: run from its first reading alone, a joint is %.2f of the at-once error" % (name, worst))
                continue
            ok("%s: run from its first reading alone, every joint under half the at-once error (worst %.2f)" % (name, worst))
    print("%d checks" % checks)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""The judge of the first task's baselines (docs/sim.md; cancho-rl's milestone C0): `tools/reach.cho` run as a
program, and what its lines must say before a policy is trained against `src/reach.cho`.

    python3 tests/reach_check.py <build/reach>

The first check is that an arm asked for nothing is refused nothing: with a tower that is not the robot's own
(docs/sim.md, section 5) the rest pose is refused and every environment ends at its third cycle.

What it holds: the same arguments give the same line; many environments at once give what each gives alone; the
scripted policy reaches and the three that are not trying do not (a reward that standing still, pushing every
joint one way or moving at random could earn would be no reward); and how many cycles a second it runs. It does
not compute a reward itself: the distance is the kinematics', which has its own differential.

Prints one `ok` line a check and ends 0, or says what failed and ends 1.
"""

import subprocess
import sys
import time

checks = 0


def ok(text):
    global checks
    checks += 1
    print("ok", text)


def fail(text):
    print("FAILED:", text)
    sys.exit(1)


def run(program, policy, seed, envs):
    out = subprocess.run([program, policy, str(seed), str(envs)], capture_output=True, text=True)
    if out.returncode != 0:
        fail("reach %s %d %d ended %d" % (policy, seed, envs, out.returncode))
    words = out.stdout.split()
    if len(words) != 16 or words[0] != "policy" or words[1] != policy:
        fail("reach %s %d %d said: %s" % (policy, seed, envs, out.stdout.strip()))
    line = {words[i]: int(words[i + 1]) for i in range(2, 16, 2)}
    line["text"] = out.stdout
    return line


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    program = sys.argv[1]
    policies = ["still", "push", "jam", "random", "scripted"]

    first = run(program, "still", 1, 4)
    if first["cycles"] != 4 * 120 or first["refused"] != 0:
        fail("an arm asked for nothing ran %d cycles of 480 with %d refusals: is the tower the robot's own?"
             % (first["cycles"], first["refused"]))
    ok("four arms asked for nothing run their 120 cycles each, none refused")

    for policy in policies:
        if run(program, policy, 7, 50)["text"] != run(program, policy, 7, 50)["text"]:
            fail("%s: the same arguments gave another line" % policy)
    ok("the same arguments give the same line, for each of the five policies")

    for policy in policies:
        alone = [run(program, policy, 20 + i, 1) for i in range(12)]
        together = run(program, policy, 20, 12)
        for key in ("cycles", "near", "refused"):
            if sum(a[key] for a in alone) != together[key]:
                fail("%s: %s is %d for twelve at once and %d for the twelve alone"
                     % (policy, key, together[key], sum(a[key] for a in alone)))
        if abs(sum(a["return"] for a in alone) - 12 * together["return"]) > 12:
            fail("%s: the return of twelve at once is not the mean of the twelve alone" % policy)
    ok("twelve environments at once give what the twelve give alone, for each policy")

    table = {}
    for policy in policies:
        runs = [run(program, policy, seed, 200) for seed in (1, 1001, 2001)]
        table[policy] = runs
        print("   %-8s return %s  final %s mm  near %s of 200  refused %s"
              % (policy, " ".join("%.2f" % (r["return"] / 1000) for r in runs),
                 " ".join("%.1f" % (r["final"] / 1000) for r in runs),
                 " ".join(str(r["near"]) for r in runs), " ".join(str(r["refused"]) for r in runs)))
    for k in range(3):
        scripted = table["scripted"][k]
        for other in ("still", "push", "jam", "random"):
            if table[other][k]["return"] * 2 > scripted["return"] * 3:
                fail("%s earns %d where the scripted policy earns %d: the reward does not ask for the reach"
                     % (other, table[other][k]["return"], scripted["return"]))
            if table[other][k]["near"] * 4 > scripted["near"]:
                fail("%s ends near the target %d times of 200, the scripted policy %d" % (other, table[other][k]["near"], scripted["near"]))
        if scripted["near"] < 60 or scripted["final"] > 25000:
            fail("the scripted policy ends within a centimetre %d times of 200, %d um away on average" % (scripted["near"], scripted["final"]))
        if table["still"][k]["near"] != 0 or table["still"][k]["refused"] != 0:
            fail("standing still ended near a target, or was refused")
        if table["jam"][k]["return"] >= table["still"][k]["return"]:
            fail("being refused on purpose earns %d, standing still %d: an episode ended by refusals pays"
                 % (table["jam"][k]["return"], table["still"][k]["return"]))
    ok("over three seeds of 200: the scripted policy reaches, still, push, jam and random each earn under two thirds of it,")
    ok("and being refused on purpose earns less than standing still")
    ok("and none of the four ends near a target a quarter as often")

    began = time.time()
    many = run(program, "random", 1, 2000)
    took = time.time() - began
    rate = many["cycles"] / took
    print("   %d cycles of 2,000 environments at once in %.2f s: %.0f cycles a second" % (many["cycles"], took, rate))
    if rate < 10000:
        fail("under 10,000 cycles a second")
    ok("2,000 environments at once run over 10,000 cycles a second")

    for bad in (["walk", "1", "1"], ["still", "x", "1"], ["still", "1", "0"], ["still", "1"]):
        if subprocess.run([program] + bad, capture_output=True).returncode != 2:
            fail("reach %s did not end 2" % " ".join(bad))
    ok("a policy that is none, a seed that is no number, no environment and a missing word each end 2")
    print("%d checks" % checks)
    return 0


if __name__ == "__main__":
    sys.exit(main())

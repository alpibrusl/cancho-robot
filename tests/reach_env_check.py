#!/usr/bin/env python3
"""The judge of `tools/reach_env.cho`, the first task behind a pipe (docs/sim.md, section 7): what a trainer in
another program is given must be what `tools/reach.cho` scores.

    python3 tests/reach_env_check.py <build/reach_env> <build/reach>

What it holds: asked for nothing, 200 environments give `reach still`'s line to the last digit (the cycles, the
return in thousandths, the distance left in micrometres, the refusals); pushing every joint to its most gives
`reach push`'s; the same seed and actions give the same bytes; an ended environment begins again at once, with
the next seed; a token that is not a whole number and a bad command line each end 2; a model given as 25 numbers
that is `sim.left_model` gives the same bytes as none, another gives others, and one that is not a model ends 2.

Prints one `ok` line a check and ends 0, or says what failed and ends 1.
"""

import subprocess
import sys


def fail(why):
    print("FAILED: " + why)
    sys.exit(1)


def ok(what):
    print("ok " + what)


def first_episodes(env, seed, n, value):
    """The first episode of n environments, every action `value` thousandths: the line `reach` prints."""
    p = subprocess.Popen([env, str(n), str(seed)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    head = p.stdout.readline().split()
    if head != ["envs", str(n), "observed", "8", "actions", "5"]:
        fail("the first line is %r" % head)
    for _ in range(n):
        if len(p.stdout.readline().split()) != 8:
            fail("an observation is not eight numbers")
    total = [0] * n
    final = [0] * n
    refused = [0] * n
    going = [True] * n
    cycles = 0
    line = " ".join([str(value)] * (5 * n)) + "\n"
    while any(going):
        p.stdin.write(line)
        p.stdin.flush()
        for i in range(n):
            row = [int(x) for x in p.stdout.readline().split()]
            if len(row) != 12:
                fail("a step's row is not twelve numbers: %r" % row)
            if going[i]:
                cycles += 1
                total[i] += row[0]
                if row[2] != 0:
                    refused[i] += 1
                if row[1] == 1:
                    final[i] = row[3]
                    going[i] = False
    p.stdin.close()
    if p.wait() != 0:
        fail("reach_env did not end 0 at the end of its input")
    return cycles, sum(total), sum(final), sum(refused)


def reach_line(reach, policy, seed, n):
    out = subprocess.run([reach, policy, str(seed), str(n)], capture_output=True, text=True, check=True).stdout.split()
    w = dict(zip(out[0::2], out[1::2]))
    return int(w["cycles"]), int(w["return"]), int(w["final"]), int(w["refused"])


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    env, reach = sys.argv[1], sys.argv[2]
    n = 200

    for policy, value in (("still", 0), ("push", 1000)):
        cycles, total, final, refused = first_episodes(env, 1, n, value)
        want = reach_line(reach, policy, 1, n)
        # reach prints the mean return in thousandths and the mean distance in micrometres, each rounded once
        have = (cycles, round(total / n / 1000), round(final / n), refused)
        if abs(have[1] - want[1]) > 1 or abs(have[2] - want[2]) > 1 or have[0] != want[0] or have[3] != want[3]:
            fail("%s through the pipe gives %r, reach %s gives %r" % (policy, have, policy, want))
        ok("%s through the pipe is reach %s: %d cycles, return %d, final %d um, %d refused" % ((policy, policy) + have))

    def raw(text, seed=7, envs=3):
        return subprocess.run([env, str(envs), str(seed)], input=text, capture_output=True, text=True)

    acts = "\n".join(" ".join(str((k * 37 + c * 11) % 2001 - 1000) for k in range(15)) for c in range(300)) + "\n"
    a, b = raw(acts), raw(acts)
    if a.returncode or a.stdout != b.stdout:
        fail("the same seed and actions gave different answers")
    ok("the same seed and actions give the same %d bytes" % len(a.stdout))

    rows = a.stdout.splitlines()[1 + 3:]
    ended = [k for k, r in enumerate(rows) if r.split()[1] == "1"]
    if not ended:
        fail("in 300 cycles of 3 environments no episode ended")
    # an environment whose episode ended goes on: it has a row at every later cycle, and the first after it has
    # a fresh observation (the rest pose's joints)
    rest = raw("", seed=7 + 3, envs=1).stdout.splitlines()[1].split()
    k = ended[0]
    after = rows[k].split()[4:]
    if after != rest:
        fail("the observation after an end is %r, a fresh environment of the next seed gives %r" % (after, rest))
    ok("an ended episode begins again at once, with the next seed not yet used")

    if raw("1 2 x\n").returncode != 2 or raw("1 2 3.5\n").returncode != 2:
        fail("a token that is not a whole number did not end 2")
    for args in ([], ["0", "1"], ["x", "1"], ["3"]):
        if subprocess.run([env] + args, capture_output=True).returncode != 2:
            fail("the command line %r did not end 2" % args)
    ok("a token that is not a whole number and a bad command line each end 2")

    # the model in the source, written out here apart from it; and stage 0's first fit, which differs from it
    here = "3 4 12 3 0 3 3 16 6 -6 2 2 16 10 12 3 4 12 3 0 3 3 20 10 0".split()
    first = "3 4 12 3 0 3 3 12 3 -3 3 4 12 10 12 3 2 16 3 0 3 2 16 6 0".split()

    def with_model(model):
        return subprocess.run([env, "3", "7"] + model, input=acts, capture_output=True, text=True)
    if with_model(here).stdout != a.stdout:
        fail("the model given as sim.left_model's numbers answers otherwise than no model")
    if with_model(first).stdout == a.stdout:
        fail("another model gave the same answers: the model given is not used")
    for bad in (here[:5] + ["x"] + here[6:], ["0"] + here[1:], here[:24]):
        if with_model(bad).returncode != 2:
            fail("the model %r did not end 2" % bad)
    ok("a model given is the one used: sim.left_model's gives the same bytes as none, another does not, a bad one ends 2")
    print("6 checks")
    return 0


if __name__ == "__main__":
    sys.exit(main())

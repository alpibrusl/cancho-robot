#!/usr/bin/env python3
"""`policy.act` against the trainer's network (cancho-os docs/policy.md, D4): the weights the trainer exported, 1,000
observations, and torch's actions for them in float64 (cancho-rl scripts/c1_export.py writes the three files of
tests/policy/). The driver is given the weights and the observations as bits, and answers bits.

    python3 tests/policy_check.py <build/policy_driver> [<folder>: default tests/policy]

Checks, each printed `ok` or ending 1:
  - every action is within 1e-12 of torch's;
  - the action as it is sent (thousandths, clipped, rounded) is torch's on every input, except one within 1e-9 of a
    rounding boundary, which is counted;
  - one weight changed by one bit in its last place changes some action's bits, and a weight of the last layer
    changed in sign moves one past the bound: the driver uses the weights it is given;
  - a file with a weight too few ends 2.
"""
import os, struct, subprocess, sys

driver = sys.argv[1]
folder = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), "policy")
BOUND = 1e-12


def fail(why):
    print("FAIL", why); sys.exit(1)


def ok(what):
    print("ok", what)


def f(b):
    return struct.unpack("<d", struct.pack("<q", int(b)))[0]


lines = open(os.path.join(folder, "weights.txt")).read().split("\n")
if not lines[0].startswith("policy 13 64 64 5 tanh"):
    fail("weights.txt does not begin with its shape")
weights = [w for w in lines[1:] if w]
inputs = open(os.path.join(folder, "inputs.txt")).read()
expected = [[f(x) for x in l.split()] for l in open(os.path.join(folder, "expected.txt")) if l.strip()]
if len(weights) != 5381 or len(expected) != 1000:
    fail("the folder holds %d weights and %d expected lines" % (len(weights), len(expected)))


def run(ws):
    r = subprocess.run([driver], input="\n".join(ws) + "\n" + inputs, capture_output=True, text=True)
    return r.returncode, [[f(x) for x in l.split()] for l in r.stdout.splitlines()]


def worst(got):
    if len(got) != len(expected):
        return float("inf")
    return max(abs(g - e) for gl, el in zip(got, expected) for g, e in zip(gl, el))


def sent(x):
    v = max(-1000.0, min(1000.0, x * 1000.0))
    return int(round(v))


code, got = run(weights)
if code != 0:
    fail("the driver ended %d" % code)
w = worst(got)
if not w <= BOUND:
    fail("an action is %.3g from torch's, over %g" % (w, BOUND))
ok("1,000 actions within %g of torch's in float64 (the worst %.2g)" % (BOUND, w))

near = 0; differ = 0
for gl, el in zip(got, expected):
    for g, e in zip(gl, el):
        frac = (e * 1000.0) % 1.0
        if abs(frac - 0.5) < 1e-6 and abs(e) < 1.0:
            near += 1
        elif sent(g) != sent(e):
            differ += 1
if differ:
    fail("%d actions sent differ from torch's" % differ)
ok("the 5,000 actions as sent are torch's (%d within 1e-9 of a boundary, not counted)" % near)

ws = list(weights); ws[0] = str(int(ws[0]) ^ 1)
if run(ws)[1] == got:
    fail("weight 0 changed in its last bit and every action stayed the same bits: the driver does not use it")
ws = list(weights); ws[5381 - 7] = str(int(ws[5381 - 7]) ^ (1 << 63))
if worst(run(ws)[1]) <= BOUND:
    fail("a last layer's weight changed in sign and every action stayed within the bound")
ok("a weight changed in its last bit changes an action's bits, and a last layer's weight in sign moves one past the bound")

if subprocess.run([driver], input="\n".join(weights[:-1]) + "\n", capture_output=True, text=True).returncode != 2:
    fail("a weight too few did not end 2")
ok("a weight too few ends 2")
print("4 checks")

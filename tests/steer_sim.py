#!/usr/bin/env python3
"""tools/steer.sh, lift.sh and walk.sh on an arm and a camera that are not the ones their arithmetic believes in.

    python3 tests/steer_sim.py                       the checks, build/eye built before
    python3 tests/steer_sim.py say|look <state> ...  what the script runs in place of the board and the camera

The arm here has joints off by degrees from the angles it says, a shoulder whose scale is wrong, an elbow that stops short
going out, and a lens of another length, turned and moved: the rough camera in the taught file misses far poses by some
tens of pixels, as the real one did (2026-12-13). The judge is where the cap truly is in the true gripper, against where the
good grasp had it. No picture and no arm is used. One `ok`/`FAIL` line a check; the exit status is the failures.
"""
import json
import os
import subprocess
import sys
import tempfile

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from fitcam_check import forward

GOOD = np.array([3.692, -30.153, 52.879, 82.637, 0.351])
HOVER = [-3, -47, 47, 100, 8]
ROUGH = dict(f=492.0, turn=[0.0, 0.0, 0.0], move=[0.0, 0.0, 0.0])
TRUE = dict(f=530.0, turn=[0.03, -0.02, 0.04], move=[0.002, -0.002, 0.004])


def truly(said):
    """The joints as they are, when the arm says `said`."""
    return np.array(said) * [1.0, 1.02, 1.0, 1.0, 1.0] + [0.4, 0.3, 1.2, -1.6, 0.5]


def lens(c):
    """Row-major 3 x 4: gripper metres to pixels. The camera looks along the jaws from 15 cm behind their tips."""
    z = np.array([0.25, 0.03, 0.97]) / np.linalg.norm([0.25, 0.03, 0.97])
    x = np.cross([0.97, 0.0, -0.25], z)
    r = Rotation.from_rotvec(c["turn"]).as_matrix() @ np.vstack([-x / np.linalg.norm(x), np.cross(z, -x / np.linalg.norm(x)), z])
    back = np.array([-0.045, -0.006, -0.14]) + c["move"]
    return np.array([[c["f"], 0, 320], [0, c["f"], 240], [0, 0, 1.0]]) @ np.hstack([r, (-r @ back)[:, None]])


def in_gripper(joints, x):
    t = forward(joints)
    return t[:3, :3].T @ (np.array(x) - t[:3, 3])


def pixel(p, g):
    h = p @ np.append(g, 1.0)
    return h[:2] / h[2]


def say(path, text):
    s = json.load(open(path))
    words = text.split()
    s["said"] = s.get("said", 0) + 1
    if words[:2] == ["arm", "pose"]:
        if s.get("cut") and s["said"] % 2:
            print("deg, its range 1 to 2")
        else:
            for i, v in enumerate(s["pose"]):
                print("joint %d: %d mdeg, its range 1 to 2" % (i + 1, round(v * 1000)))
            print("gripper at x %d y %d z %d um" % tuple(np.round(forward(s["pose"])[:3, 3] * 1e6)))
    elif words[:2] == ["arm", "rest"]:
        s["off"] = s.get("off", []) + ["arm"]
        print("torque off on servos 1 to 5")
    elif words[0] == "gripper" and len(words) == 2:
        # the jaws: each line kept with the pose it was typed at; a close near the table holds unless told there is nothing
        if words[1] == "rest":
            s["off"] = s.get("off", []) + ["gripper"]
            print("torque off on servo 6")
        elif s.get("mute") == words[1]:
            print("the gripper did not answer")
        else:
            s["jaws"] = s.get("jaws", []) + [[words[1], s["pose"], s.get("steps", 0)]]
            if words[1] == "open":
                print("gripper open: there, at 49 % (2761 ticks), load 2.8 %; at most 43 ticks behind, load 11.2 %")
            elif forward(s["pose"])[2, 3] < 0.06 and not s.get("empty"):
                print("gripper close: holding at 4 % (2136 ticks), load 13.2 %; at most 58 ticks behind, load 17.6 %")
            else:
                print("gripper close: empty, shut at 0 % (2072 ticks), load 2.4 %; at most 41 ticks behind, load 10.8 %")
    elif words[:2] == ["arm", "step"]:
        to = [float(w) for w in words[2:]]
        s["steps"] = s.get("steps", 0) + 1
        if s["steps"] == s.get("refuse"):
            print("refused: collision.tower")
        elif max(abs(a - b) for a, b in zip(to, s["asked"])) > 4.5:
            print("refused: ik.jump")
        else:
            out = to[2] < s["asked"][2]
            back = s.get("back", 0.0) if to[2] > s["asked"][2] else 0.0  # the elbow short coming back too, when asked
            s["asked"] = to
            s["pose"] = [to[0] - 0.3, to[1] + 0.5, to[2] + (1.8 if out else 0.1) - back, to[3] - 0.2, to[4] + 0.35]
            print("there" if not out else "not there: joint 3 is 1800 mdeg short")
    json.dump(s, open(path, "w"))


def look(path, words):
    s = json.load(open(path))
    s["looks"] = s.get("looks", 0) + 1
    json.dump(s, open(path, "w"))
    if s.get("silent", [0, 0])[0] < s["looks"] <= s.get("silent", [0, 0])[1]:
        return
    at = pixel(lens(TRUE), in_gripper(truly(s["pose"]), s["cap"])) + np.random.default_rng(s["looks"]).normal(0, 0.5, 2)
    if forward(s["pose"])[2, 3] < s.get("skew", [-1.0, 0])[0]:  # half the mark in shade: its middle is seen to one side
        at = at + [0, s["skew"][1]]
    part = [int(w) for w in words[7:]] or [0, 639, 0, 479]
    shaded = forward(s["pose"])[2, 3] < s.get("low", -1.0)  # the jaws' shade: no mark once the gripper is this low
    if shaded or s.get("steps", 0) >= s.get("lost", 10**6) or not (part[0] <= at[0] <= part[1] and part[2] <= at[1] <= part[3]):
        print("none 3")
    elif s["looks"] <= s.get("scatter", 0):  # the camera not settled, or a poor light: the colour all over, its middle elsewhere
        print("spot 900 %d %d 92 445 120 479" % (round((at[0] - 135) * 1000), round((at[1] + 150) * 1000)))
    else:
        print("spot 500 %d %d 0 0 0 0" % (round(at[0] * 1000), round(at[1] * 1000)))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        # the good grasp: the cap 9 mm to one side of the gripper's point and 10 along the opening, seen by the true camera
        held = np.array([-0.009, -0.010, -0.001])
        t = forward(truly(GOOD))
        cap = t[:3, :3] @ held + t[:3, 3]
        seen = pixel(lens(TRUE), held)
        rough = lens(ROUGH)
        place = least_squares(lambda b: pixel(rough, in_gripper(GOOD, [b[0], b[1], cap[2]])) - seen, cap[:2], x_scale=1e-3).x
        place = [place[0], place[1], cap[2]]
        p9 = rough.ravel() / np.abs(rough).max()
        taught = os.path.join(tmp, "taught.txt")
        with open(taught, "w") as f:
            f.write("place %s\n" % " ".join(str(round(v * 1e6)) for v in place))
            f.write("projection %s\n" % " ".join(str(round(v * 1e9)) for v in p9))
            f.write("good %s\n" % " ".join(str(round(v * 1000)) for v in GOOD))

        def walk(**state):
            path = os.path.join(tmp, "state.json")
            wait = str(state.pop("WAIT", 5))
            blind = state.pop("BLIND", None)
            json.dump(dict(dict(pose=[v + 0.2 for v in HOVER], asked=HOVER, cap=list(cap)), **state), open(path, "w"))
            me = "%s %s" % (sys.executable, os.path.abspath(__file__))
            say_ = os.path.join(tmp, "say.sh")
            with open(say_, "w") as f:
                f.write('#!/bin/sh\nexec %s say %s "$1"\n' % (me, path))
            os.chmod(say_, 0o755)
            env = dict(os.environ, SAY=say_, LOOK="%s look %s" % (me, path), YES="yes", WAIT=wait)
            if blind is not None:
                env["BLIND"] = str(blind)
            done = subprocess.run(["sh", os.path.join(here, "..", "tools", "steer.sh"), taught] + [str(v) for v in HOVER], env=env, capture_output=True, text=True, timeout=600)
            return done.returncode, done.stdout + done.stderr, json.load(open(path))

        def lift(words, **state):
            path = os.path.join(tmp, "state.json")
            if state:
                json.dump(state, open(path, "w"))
            say_ = os.path.join(tmp, "say.sh")
            env = dict(os.environ, SAY=say_, YES="yes", WALK=os.path.join(tmp, "lift.walk"))
            done = subprocess.run(["sh", os.path.join(here, "..", "tools", "lift.sh")] + [str(w) for w in words], env=env, capture_output=True, text=True, timeout=300)
            return done.returncode, (done.stdout + done.stderr).strip(), json.load(open(path))

        def check(name, good, detail):
            nonlocal failures
            print(("ok   " if good else "FAIL ") + name + ": " + detail, flush=True)
            failures += 0 if good else 1

        for name, by, more in (("where it was", (0, 0), {}), ("moved", (0.015, -0.012), {}), ("moved the other way", (-0.010, 0.018), {}), ("half the answers cut", (0.008, 0.008), dict(cut=1))):
            there = [cap[0] + by[0], cap[1] + by[1], cap[2]]
            code, out, s = walk(cap=there, **more)
            off = (in_gripper(truly(s["pose"]), there) - held) * 1000
            check(name, code == 0 and "round it" in out and np.abs(off).max() < 2.5, "exit %d, %d steps, the cap %s mm from the good grasp's place" % (code, s.get("steps", 0), np.round(off, 1).tolist()))
        for name, state, want in (("a refusal", dict(refuse=5), "refused: collision.tower"), ("the mark lost", dict(lost=6), "the mark is not where it should be"), ("no mark at all", dict(lost=0), "the mark is not seen")):
            code, out, s = walk(**state)
            last = out.strip().splitlines()[-1] if out.strip() else ""
            most = dict(refuse=5, lost=12).get(next(iter(state)), 0) if state.get("lost") != 0 else 0
            check(name, code == 1 and last.startswith("stopped:") and want in last and s.get("steps", 0) <= most, "exit %d after %d steps, %r" % (code, s.get("steps", 0), last[:80]))
        # the camera's machine says nothing for a while (seven looks), then answers: the walk goes on; never again: stopped, and it says which.
        code, out, s = walk(silent=[12, 19], WAIT=0)
        off = (in_gripper(truly(s["pose"]), cap) - held) * 1000
        check("the camera silent a while", code == 0 and "round it" in out and np.abs(off).max() < 2.5, "exit %d, %d looks, the cap %s mm from the good grasp's place" % (code, s["looks"], np.round(off, 1).tolist()))
        code, out, s = walk(silent=[12, 10**6], WAIT=0)
        last = out.strip().splitlines()[-1] if out.strip() else ""
        check("the camera silent for good", code == 1 and "the camera did not answer" in last and "mark is not" not in last and s["looks"] == 25, "exit %d after %d looks, %r" % (code, s["looks"], last[:60]))

        # the mark lost in the jaws' shade from 11 mm up (stage 7000 and lower): the stages left go by the arm's geometry, and
        # it says so; with BLIND=-1 that is a stop, as it is when the mark goes higher up (the check above).
        low = forward(GOOD)[2, 3] + 0.011
        for name, by in (("the mark shaded near the cap", (0, 0)), ("shaded, and moved", (0.012, -0.010))):
            there = [cap[0] + by[0], cap[1] + by[1], cap[2]]
            code, out, s = walk(cap=there, low=low)
            off = (in_gripper(truly(s["pose"]), there) - held) * 1000
            check(name, code == 0 and "the last 4 stages without the camera" in out and out.count("not seen, taken at") == 4 and np.abs(off).max() < 4.0, "exit %d, the cap %s mm from the good grasp's place, %r" % (code, np.round(off, 1).tolist(), out.strip().splitlines()[-1][:60]))
        looks = open(os.path.join(here, "..", "build", "steer.looks")).read().splitlines()
        check("the looks kept", looks[0] == "stage first" and sum(l.startswith("stage ") for l in looks) == 8 and sum(l.startswith("spot ") for l in looks) == 20 and sum(l.startswith("none ") for l in looks) == 20, "%d lines, %d stages, %d spot, %d none" % (len(looks), sum(l.startswith("stage ") for l in looks), sum(l.startswith("spot ") for l in looks), sum(l.startswith("none ") for l in looks)))
        code, out, s = walk(low=low, BLIND=-1)
        last = out.strip().splitlines()[-1] if out.strip() else ""
        check("shaded, and told never to go without", code == 1 and "the mark is not where it should be" in last and "not seen, taken" not in out, "exit %d, %r" % (code, last[:70]))

        # lost higher than BLIND (from 20 mm up: stage 15000), and lost low after a look 20 pixels from where it was expected: stops.
        code, out, s = walk(low=low + 0.009)
        last = out.strip().splitlines()[-1] if out.strip() else ""
        check("shaded from higher up", code == 1 and "at stage 15000:4000" in last and "not seen, taken" not in out, "exit %d, %r" % (code, last[:75]))
        code, out, s = walk(low=low, skew=[low + 0.009, 20])
        last = out.strip().splitlines()[-1] if out.strip() else ""
        check("shaded after a look that was off", code == 1 and "at stage 7000:4000" in last and "not seen, taken" not in out, "exit %d, %r" % (code, last[:75]))

        # the lift: the elbow stops 1.8 degrees short going out, so the first steps leave it low; and down again, to where it began.
        grasp = [18, -28, 51, 82, 0]
        begin = dict(pose=[17.67, -28.13, 51.21, 82.2, 0.35], asked=grasp)
        z0 = forward(begin["pose"])[:3, 3]
        code, out, s = lift([14000] + grasp, **begin)
        rose = (forward(s["pose"])[:3, 3] - z0) * 1000
        check("a lift", code == 0 and out.startswith("lifted:") and abs(rose[2] - 14) < 1.5 and np.abs(rose[:2]).max() < 1.5, "exit %d, %d steps, the gripper moved %s mm" % (code, s.get("steps", 0), np.round(rose, 1).tolist()))
        code, out, s2 = lift(["down"])
        down_said = out
        check("down again", code == 0 and s2["asked"] == grasp and s2["steps"] == 2 * s["steps"], "exit %d, at %s after %d steps" % (code, s2["asked"], s2["steps"]))
        code, out, s = lift([14000] + grasp, refuse=2, **begin)
        check("a lift refused", code == 1 and "refused: collision.tower" in out and s["steps"] == 2, "exit %d after %d steps, %r" % (code, s["steps"], out.splitlines()[-1][:60]))
        # down says how far from the start it ended: within 1.5 mm above, and 1 when the elbow comes back 1.5 degrees short.
        check("down says where", "um from where it was then" in down_said and int(down_said.split("the gripper ")[1].split()[0]) < 1500, repr(down_said[-70:]))
        code, out, s = lift([14000] + grasp, **begin)
        json.dump(dict(s, back=1.5), open(os.path.join(tmp, "state.json"), "w"))
        code, out, s2 = lift(["down"])
        ended = np.linalg.norm(forward(s2["pose"])[:3, 3] - z0) * 1000
        check("down ends off", code == 1 and s2["asked"] == grasp and "not back where the lift began" in out and ended > 1.5, "exit %d, truly %.1f mm off, %r" % (code, ended, out.splitlines()[-1][:70]))

        # carry.sh: after a lift, the base turned and the thing down again at its height; a way the safety core refuses is not begun.
        def carry(turn, **more):
            path = os.path.join(tmp, "state.json")
            if more:
                json.dump(dict(json.load(open(path)), **more), open(path, "w"))
            env = dict(os.environ, SAY=os.path.join(tmp, "say.sh"), YES="yes", WALK=os.path.join(tmp, "lift.walk"))
            done = subprocess.run(["sh", os.path.join(here, "..", "tools", "carry.sh"), str(turn)], env=env, capture_output=True, text=True, timeout=300)
            return done.returncode, (done.stdout + done.stderr).strip(), json.load(open(path))

        code, out, s = lift([30000] + grasp, **begin)
        lifted = s["steps"]
        code, out, s2 = carry(-20)
        at = forward(s2["pose"])[:3, 3]
        want = forward([begin["pose"][0] - 20] + begin["pose"][1:])[:3, 3]
        moved = np.linalg.norm(at[:2] - z0[:2]) * 1000
        check("a carry", code == 0 and out.startswith("carried:") and s2["asked"] == [-2.0] + [float(v) for v in grasp[1:]] and s2["steps"] == 2 * lifted + 5 and np.abs(at - want).max() < 0.0015 and moved > 20,
              "exit %d, %d steps, the gripper %.1f mm to the side, %.1f mm up, %s mm from the same pose turned" % (code, s2["steps"], moved, (at[2] - z0[2]) * 1000, np.round((at - want) * 1000, 1).tolist()))
        code, out, s3 = carry(-20)
        check("a carry with no lift", code == 2 and s3["steps"] == s2["steps"], "exit %d, %r" % (code, out[-45:]))
        code, out, s = lift([30000] + grasp, **begin)
        code, out, s2 = carry(30)
        check("a carry into the tower", code == 1 and "nothing moved" in out and s2["steps"] == s["steps"], "exit %d, %d steps more, %r" % (code, s2["steps"] - s["steps"], out[-70:]))
        code, out, s2 = carry(-20, refuse=s["steps"] + 3)
        check("a carry refused", code == 1 and "refused: collision.tower" in out and s2["steps"] == s["steps"] + 3, "exit %d, %d steps more" % (code, s2["steps"] - s["steps"]))
        code, out, s = lift([30000] + grasp, **begin)
        code, out, s2 = carry(-20, back=2.5)
        check("a carry that ends high", code == 1 and "not at the height" in out, "exit %d, %r" % (code, out.splitlines()[-1][:70]))

        # walk.sh: a kept walk from its first pose, and back; from another pose, or with a jump in the file, nothing is asked.
        REST = [4, -101, 96, -95, 8]
        kept = os.path.join(here, "..", "taught", "hover.walk")
        count = len(open(kept).read().split("\n")) - 2

        def go(words, **state):
            path = os.path.join(tmp, "state.json")
            json.dump(state, open(path, "w"))
            done = subprocess.run(["sh", os.path.join(here, "..", "tools", "walk.sh")] + words, env=dict(os.environ, SAY=os.path.join(tmp, "say.sh"), YES="yes"), capture_output=True, text=True, timeout=300)
            return done.returncode, (done.stdout + done.stderr).strip(), json.load(open(path))

        code, out, s = go([kept], pose=[3.6, -100.8, 95.9, -94.9, 7.6], asked=REST)
        check("a walk", code == 0 and out.startswith("walked: %d steps" % count) and s["asked"] == HOVER and s["steps"] == count, "exit %d, %r" % (code, out[-40:]))
        code, out, s = go(["back", kept], pose=s["pose"], asked=HOVER)
        check("a walk back", code == 0 and s["asked"] == REST and s["steps"] == count, "exit %d, %r" % (code, out[-40:]))
        code, out, s = go(["back", kept], pose=[-23.2, -28.6, 52.1, 81.8, 0.3], asked=[-23, -29, 52, 82, 0])
        check("a walk from elsewhere", code == 1 and "nothing moved" in out and s.get("steps", 0) == 0, "exit %d, %d steps, %r" % (code, s.get("steps", 0), out[-60:]))
        code, out, s = go([kept], pose=[3.6, -100.8, 95.9, -94.9, 7.6], asked=REST, cut=1, said=1)
        check("a walk, half the answers cut", code == 0 and s["asked"] == HOVER, "exit %d, %r" % (code, out[-40:]))
        code, out, s = go([kept], pose=[3.6, -100.8, 95.9, -94.9, 7.6], asked=REST, refuse=30)
        check("a walk refused", code == 1 and "refused: collision.tower" in out and s["steps"] == 30, "exit %d after %d steps" % (code, s["steps"]))
        jump = os.path.join(tmp, "jump.walk")
        open(jump, "w").write("4 -101 96 -95 8\n0 -101 96 -95 8\n-3 -101 96 -90 8\n")
        code, out, s = go([jump], pose=[3.6, -100.8, 95.9, -94.9, 7.6], asked=REST)
        check("a walk with a jump in it", code == 2 and "5 degrees" in out and s.get("steps", 0) == 0, "exit %d, %r" % (code, out[-70:]))

        # taught/home.walk: from round the cap, the jaws open, up off it and to rest; it is no way from the hover.
        home = os.path.join(here, "..", "taught", "home.walk")
        steps = len(open(home).read().split("\n")) - 2
        code, out, s = go([home], pose=[1.7, -27.9, 50.3, 82.0, 0.3], asked=[2, -28, 50, 82, 0])
        check("the walk home", code == 0 and out.startswith("walked: %d steps" % steps) and s["asked"] == REST and s["steps"] == steps and steps == 85, "exit %d, %r" % (code, out[-40:]))
        rows = [[int(v) for v in line.split()] for line in open(home).read().split("\n") if line]
        tops = [forward(r)[2, 3] for r in rows[:4]]
        check("the walk home begins upwards", all(b > a for a, b in zip(tops, tops[1:])) and (tops[3] - tops[0]) * 1000 > 15, "the gripper's point %s mm up over the first three steps" % np.round([(t - tops[0]) * 1000 for t in tops], 1).tolist())
        code, out, s = go([home], pose=[-3.2, -47.2, 47.2, 99.6, 8.3], asked=HOVER)
        check("the walk home from the hover", code == 1 and "nothing moved" in out and s.get("steps", 0) == 0, "exit %d, %d steps, %r" % (code, s.get("steps", 0), out[-60:]))

        # pick.sh: the whole of it on one word. The jaws' lines are kept with the pose each was typed at.
        def pick(turn, env=None, **state):
            path = os.path.join(tmp, "state.json")
            json.dump(dict(dict(pose=[3.6, -100.8, 95.9, -94.9, 7.6], asked=REST, cap=list(cap)), **state), open(path, "w"))
            me = "%s %s" % (sys.executable, os.path.abspath(__file__))
            e = dict(os.environ, SAY=os.path.join(tmp, "say.sh"), LOOK="%s look %s" % (me, path), YES="yes", WAIT="0", **(env or {}))
            done = subprocess.run(["sh", os.path.join(here, "..", "tools", "pick.sh"), taught, str(turn)], env=e, capture_output=True, text=True, timeout=900)
            s = json.load(open(path))
            return done.returncode, (done.stdout + done.stderr).strip(), s, [j[0] for j in s.get("jaws", [])]

        def near_rest(s):
            return max(abs(a - b) for a, b in zip(s["pose"], REST)) < 1.0 and s["asked"] == REST and s.get("off") == ["gripper", "arm"]

        code, out, s, jaws = pick(-20)
        closed = (in_gripper(truly(s["jaws"][1][1]), cap) - held) * 1000 if len(jaws) > 1 else np.array([99.0])
        turned = s["jaws"][2][1][0] - s["jaws"][1][1][0] if len(jaws) > 2 else 0
        check("a pick and a carry", code == 0 and out.splitlines()[-1].startswith("picked: set down -20 degrees") and jaws == ["open", "close", "open", "close"] and np.abs(closed).max() < 2.5 and abs(turned + 20) < 0.1 and near_rest(s),
              "exit %d, jaws %s, closed %s mm from the good grasp, let go %.1f degrees round, %r" % (code, jaws, np.round(closed, 1).tolist(), turned, out.splitlines()[-1][:60]))
        code, out, s, jaws = pick(0)
        back = np.linalg.norm(forward(s["jaws"][2][1])[:3, 3] - forward(s["jaws"][1][1])[:3, 3]) * 1000 if len(jaws) > 2 else 99
        check("a pick set down where it was", code == 0 and "set down where it was taken" in out.splitlines()[-1] and jaws == ["open", "close", "open", "close"] and back < 3.0 and near_rest(s), "exit %d, jaws %s, let go %.1f mm from where it was taken" % (code, jaws, back))
        code, out, s, jaws = pick(-20, lost=84)
        check("a pick, the mark lost", code == 1 and jaws == ["open"] and "the jaws were not closed" in out.splitlines()[-1], "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:70]))
        code, out, s, jaws = pick(-20, low=low)
        check("a pick, the last stages without the camera", code == 1 and jaws == ["open"] and "without the camera" in out.splitlines()[-1], "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:70]))
        code, out, s, jaws = pick(-20, env=dict(WITHIN="0"))
        check("a pick, the last look off", code == 1 and jaws == ["open"] and "more than 0 pixels" in out.splitlines()[-1], "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:70]))
        code, out, s, jaws = pick(-20, silent=[0, 10**6])
        check("a pick, the camera not answering", code == 1 and jaws == [] and s.get("steps", 0) == 0 and "nothing moved" in out.splitlines()[-1], "exit %d, jaws %s, %d steps, %r" % (code, jaws, s.get("steps", 0), out.splitlines()[-1][:70]))
        code, out, s, jaws = pick(-20, scatter=6)
        check("a pick, the camera settling", code == 0 and jaws == ["open", "close", "open", "close"] and near_rest(s), "exit %d, jaws %s, %d looks, %r" % (code, jaws, s["looks"], out.splitlines()[-1][:60]))
        code, out, s, jaws = pick(-20, scatter=10**6)
        check("a pick, no steady mark", code == 1 and jaws == [] and near_rest(s) and s.get("off") and "nothing was begun" in out.splitlines()[-1], "exit %d, jaws %s, %d steps, %r" % (code, jaws, s.get("steps", 0), out.splitlines()[-1][:60]))
        code, out, s, jaws = pick(-20, lost=0)
        check("a pick in the dark", code == 1 and jaws == [] and near_rest(s) and s.get("off") and "nothing was begun" in out.splitlines()[-1], "exit %d, jaws %s, %d steps, %r" % (code, jaws, s.get("steps", 0), out.splitlines()[-1][:60]))
        code, out, s, jaws = pick(-20, empty=1)
        check("a pick of nothing", code == 1 and jaws == ["open", "close"] and "did not say they hold" in out.splitlines()[-1] and s["steps"] == s["jaws"][1][2], "exit %d, jaws %s, %d steps after the close" % (code, jaws, s["steps"] - s["jaws"][-1][2]))
        code, out, s, jaws = pick(-20, mute="close")
        check("a pick, the jaws silent", code == 1 and jaws == ["open"] and "no answer" in out.splitlines()[-1], "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:70]))
        code, out, s, jaws = pick(40)
        back = np.linalg.norm(forward(s["jaws"][2][1])[:3, 3] - forward(s["jaws"][1][1])[:3, 3]) * 1000 if len(jaws) > 2 else 99
        check("a pick, the carry into the tower", code == 1 and "not carried" in out.splitlines()[-1] and jaws == ["open", "close", "open", "close"] and back < 3.0 and near_rest(s), "exit %d, jaws %s, let go %.1f mm from where it was taken, %r" % (code, jaws, back, out.splitlines()[-1][:50]))
        code, out, s, jaws = pick(0, env=dict(HIGH="-1"))
        check("a pick, the set-down too high", code == 1 and jaws == ["open", "close"] and "the jaws stay closed" in out.splitlines()[-1], "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:80]))
        steps = s["steps"]
        code, out, s, jaws = pick(-20, refuse=steps + 12)
        check("a pick, refused on the way to rest", code == 1 and jaws == ["open", "close", "open"] and "on the way to rest" in out.splitlines()[-1] and not near_rest(s), "exit %d, jaws %s, %r" % (code, jaws, out.splitlines()[-1][:60]))
    sys.exit(failures)


if __name__ == "__main__":
    if sys.argv[1:2] == ["say"]:
        say(sys.argv[2], sys.argv[3])
    elif sys.argv[1:2] == ["look"]:
        look(sys.argv[2], sys.argv[3:])
    else:
        main()

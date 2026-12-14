#!/usr/bin/env python3
"""tools/steer.sh on an arm and a camera that are not the ones its arithmetic believes in.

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
    elif words[:2] == ["arm", "step"]:
        to = [float(w) for w in words[2:]]
        s["steps"] = s.get("steps", 0) + 1
        if s["steps"] == s.get("refuse"):
            print("refused: collision.tower")
        elif max(abs(a - b) for a, b in zip(to, s["asked"])) > 4.5:
            print("refused: ik.jump")
        else:
            out = to[2] < s["asked"][2]
            s["asked"] = to
            s["pose"] = [to[0] - 0.3, to[1] + 0.5, to[2] + (1.8 if out else 0.1), to[3] - 0.2, to[4] + 0.35]
            print("there" if not out else "not there: joint 3 is 1800 mdeg short")
    json.dump(s, open(path, "w"))


def look(path, words):
    s = json.load(open(path))
    s["looks"] = s.get("looks", 0) + 1
    json.dump(s, open(path, "w"))
    if s.get("silent", [0, 0])[0] < s["looks"] <= s.get("silent", [0, 0])[1]:
        return
    at = pixel(lens(TRUE), in_gripper(truly(s["pose"]), s["cap"])) + np.random.default_rng(s["looks"]).normal(0, 0.5, 2)
    part = [int(w) for w in words[7:]] or [0, 639, 0, 479]
    if s.get("steps", 0) >= s.get("lost", 10**6) or not (part[0] <= at[0] <= part[1] and part[2] <= at[1] <= part[3]):
        print("none 3")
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
            json.dump(dict(dict(pose=[v + 0.2 for v in HOVER], asked=HOVER, cap=list(cap)), **state), open(path, "w"))
            me = "%s %s" % (sys.executable, os.path.abspath(__file__))
            say_ = os.path.join(tmp, "say.sh")
            with open(say_, "w") as f:
                f.write('#!/bin/sh\nexec %s say %s "$1"\n' % (me, path))
            os.chmod(say_, 0o755)
            env = dict(os.environ, SAY=say_, LOOK="%s look %s" % (me, path), YES="yes", WAIT=wait)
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

        # the lift: the elbow stops 1.8 degrees short going out, so the first steps leave it low; and down again, to where it began.
        grasp = [18, -28, 51, 82, 0]
        begin = dict(pose=[17.67, -28.13, 51.21, 82.2, 0.35], asked=grasp)
        z0 = forward(begin["pose"])[:3, 3]
        code, out, s = lift([14000] + grasp, **begin)
        rose = (forward(s["pose"])[:3, 3] - z0) * 1000
        check("a lift", code == 0 and out.startswith("lifted:") and abs(rose[2] - 14) < 1.5 and np.abs(rose[:2]).max() < 1.5, "exit %d, %d steps, the gripper moved %s mm" % (code, s.get("steps", 0), np.round(rose, 1).tolist()))
        code, out, s2 = lift(["down"])
        check("down again", code == 0 and s2["asked"] == grasp and s2["steps"] == 2 * s["steps"], "exit %d, at %s after %d steps" % (code, s2["asked"], s2["steps"]))
        code, out, s = lift([14000] + grasp, refuse=2, **begin)
        check("a lift refused", code == 1 and "refused: collision.tower" in out and s["steps"] == 2, "exit %d after %d steps, %r" % (code, s["steps"], out.splitlines()[-1][:60]))
    sys.exit(failures)


if __name__ == "__main__":
    if sys.argv[1:2] == ["say"]:
        say(sys.argv[2], sys.argv[3])
    elif sys.argv[1:2] == ["look"]:
        look(sys.argv[2], sys.argv[3:])
    else:
        main()

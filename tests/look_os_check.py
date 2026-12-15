#!/usr/bin/env python3
"""tools/look-os.sh, steer.sh's look asked of cancho-os: what it types at the board, and what it makes of the answer.

    python3 tests/look_os_check.py <spot built for this machine>

No board and no camera: the console is a script. The last check is the one that matters: a picture 640 by 480 with a
mark, counted by `spot` itself, against the same picture at 320 by 240 counted the way the board's kernel counts and
passed through look-os.sh. One `ok`/`FAILS` line a check; the exit status is the failures.
"""
import os
import random
import subprocess
import sys
import tempfile

here = os.path.dirname(os.path.abspath(__file__))
tool = os.path.join(here, "..", "tools", "look-os.sh")
BOX = (60, 235, 140, 235, 10, 90)


def picture():
    """640 x 480 as Y, U, V rows (U and V one a pair of pixels, as YUYV has them): grey ground, a blue ellipse at (411, 173)."""
    rng = random.Random(5)
    ys, us, vs = [], [], []
    for y in range(480):
        ry, ru, rv = [], [], []
        for x in range(640):
            inside = ((x - 411) / 37.0) ** 2 + ((y - 173) / 26.0) ** 2 <= 1
            ry.append((90 if inside else 120) + rng.randint(-3, 3))
            if x % 2 == 0:
                ru.append((200 if inside else 128) + rng.randint(-2, 2))
                rv.append((80 if inside else 128) + rng.randint(-2, 2))
        ys.append(ry), us.append(ru), vs.append(rv)
    return ys, us, vs


def yuyv(ys, us, vs):
    out = bytearray()
    for y in range(480):
        for i in range(320):
            out += bytes((ys[y][2 * i], us[y][i], ys[y][2 * i + 1], vs[y][i]))
    return bytes(out)


def board(ys, us, vs, words):
    """The kernel's line for the picture at 320 x 240 (each pixel the mean of four), counted as its `spot` counts."""
    ask = [int(w) for w in words]
    part = ask[7:] if len(ask) == 11 else [0, 319, 0, 239]
    n = sx = sy = 0
    box = [10 ** 6, -1, 10 ** 6, -1]
    for y in range(240):
        for x in range(320):
            yy = (ys[2 * y][2 * x] + ys[2 * y][2 * x + 1] + ys[2 * y + 1][2 * x] + ys[2 * y + 1][2 * x + 1] + 2) // 4
            u = (us[2 * y][x] + us[2 * y + 1][x] + 1) // 2
            v = (vs[2 * y][x] + vs[2 * y + 1][x] + 1) // 2
            if part[0] <= x <= part[1] and part[2] <= y <= part[3] and ask[0] <= yy <= ask[1] and ask[2] <= u <= ask[3] and ask[4] <= v <= ask[5]:
                n, sx, sy = n + 1, sx + x, sy + y
                box = [min(box[0], x), max(box[1], x), min(box[2], y), max(box[3], y)]
    if n < ask[6]:
        return "none %d" % n
    return "spot %d %d %d %d %d %d %d" % (n, (sx * 2000 + n) // (n * 2), (sy * 2000 + n) // (n * 2), box[0], box[1], box[2], box[3])


def main():
    if len(sys.argv) == 4 and sys.argv[1] == "console":
        # the script that stands for the board's console: keeps what was typed, answers what the test left
        open(os.path.join(sys.argv[2], "typed"), "a").write(sys.argv[3] + "\n")
        sys.stdout.write(open(os.path.join(sys.argv[2], "answer")).read().replace("%LINE%", sys.argv[3]))
        return 0
    spot = sys.argv[1]
    bad = 0

    def held(what, yes, shown=""):
        nonlocal bad
        print(("ok    " if yes else "FAILS ") + what + ("" if yes else ": " + str(shown)[:300]))
        bad += not yes

    with tempfile.TemporaryDirectory() as tmp:
        say = os.path.join(tmp, "say.sh")
        open(say, "w").write("#!/bin/sh\nexec %s %s console %s \"$1\"\n" % (sys.executable, os.path.abspath(__file__), tmp))
        os.chmod(say, 0o755)

        def look(words, answer, cam="1.3.1", env=None):
            open(os.path.join(tmp, "typed"), "w").close()
            open(os.path.join(tmp, "answer"), "w").write(answer)
            e = dict(os.environ, SAY=say, CAM=cam) if env is None else env
            done = subprocess.run(["sh", tool] + [str(w) for w in words], env=e, capture_output=True, text=True, timeout=60)
            return done.returncode, done.stdout, open(os.path.join(tmp, "typed")).read()

        noise = "> %LINE%\r\n  headers refused: 0\r\nevents no stream owns: 0\r\npixels: 320 x 240, 3 channels, from 12392 bytes, crc32 ed8a289f, mean 60 52 37, decoded in 20 ms\r\n"
        st, out, typed = look(BOX + (200,), noise + "spot 150 96500 14400 74 149 2 57\r\n> ")
        held("seven numbers: the colour as it is and a quarter of <least> are typed for the camera's place", typed == "usb cam 1.3.1 pixels spot 60 235 140 235 10 90 50\n", typed)
        held("spot's line is said for 640 x 480: the count four times, the centre twice and half a pixel, the bounds to the pixels they cover", st == 0 and out == "spot 600 193500 29300 148 299 4 115\n", (st, out))
        st, out, typed = look(BOX + (5, 301, 371, 139, 209), noise + "none 3\r\n> ", cam="1.2")
        held("eleven numbers: the part halved, <least> rounded up; none says four times the count", typed == "usb cam 1.2 pixels spot 60 235 140 235 10 90 2 150 185 69 104\n" and st == 0 and out == "none 12\n", (typed, st, out))
        st, out, typed = look(BOX + (1,), noise + "none 0\r\n> ")
        held("a <least> of 1 stays 1", typed.endswith(" 90 1\n") and out == "none 0\n", (typed, out))
        quiet = []
        for answer in ("> %LINE%\r\nno device is kept at that place (1.3.1): run usb, and see where it is\r\n> ", "> %LINE%\r\npixels: refused by the decoder, data\r\n> ", "",
                       "> %LINE%\r\nno picture passed uvc_check.judge: nothing is decoded\r\n> ", noise + "spot 150 96500\r\n> "):
            st, out, typed = look(BOX + (200,), answer)
            if st != 1 or out != "":
                quiet.append((answer[:40], st, out))
        held("when the board says neither line (no camera, a picture refused, nothing, a line cut short): nothing said, status 1", not quiet, quiet)
        wrong = []
        for words in (BOX, BOX + (200, 1), BOX + (200, 1, 2, 3, 4, 5), (60, 235, "x", 235, 10, 90, 200), (60, 235, -1, 235, 10, 90, 200), ()):
            st, out, typed = look(words, noise + "spot 150 96500 14400 74 149 2 57\r\n> ")
            if st != 2 or out != "" or typed != "":
                wrong.append((words, st, out, typed))
        st, out, typed = look(BOX + (200,), noise, env={k: v for k, v in dict(os.environ, SAY=say).items() if k != "CAM"})
        held("numbers that are not seven or eleven whole ones, or no CAM: status 2 and nothing is typed at the board", not wrong and st == 2 and typed == "", (wrong, st, typed))

        ys, us, vs = picture()
        raw = yuyv(ys, us, vs)
        far = []
        for ask in (BOX + (200,), BOX + (200, 350, 470, 140, 205), BOX + (200, 0, 100, 0, 100), BOX + (200, 411, 639, 0, 479)):
            want = subprocess.run([spot, "640", "480"] + [str(a) for a in ask], input=raw, capture_output=True, timeout=120).stdout.decode().split()
            half = [str(a) for a in ask[:6]] + [str(max((ask[6] + 3) // 4, 1))] + [str(a // 2) for a in ask[7:]]
            st, out, typed = look(ask, noise + board(ys, us, vs, half) + "\r\n> ")
            got = out.split()
            if typed.split()[5:] != half or len(got) != len(want) or got[0] != want[0]:
                far.append((ask, want, got, typed))
            elif want[0] == "spot":
                w, g = [int(x) for x in want[1:]], [int(x) for x in got[1:]]
                if abs(g[0] - w[0]) > w[0] * 0.08 or abs(g[1] - w[1]) > 1000 or abs(g[2] - w[2]) > 1000 or max(abs(g[i] - w[i]) for i in range(3, 7)) > 2:
                    far.append((ask, want, got))
        held("a mark in a picture 640 x 480, counted by spot, against the board's count of it at 320 x 240 through look-os.sh: the centre within a pixel, the bounds within two, the count within 8 %, for the whole picture and three parts", not far, far[:2])
    return bad


if __name__ == "__main__":
    sys.exit(main())

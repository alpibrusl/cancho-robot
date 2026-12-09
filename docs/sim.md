# The arm in the trainer's machine

> **Status: built on 2026-12-09, from one evening of one real arm.** Slice T6 of cancho-os's `docs/training.md`
> (section 5.6): the simulator a policy is trained against before it is tried on the body. Its joints are stage 0's
> fit of the left SO-101 arm (cancho-os `docs/stage0.md`). **It is not the arm**: its error against the real one is
> stage 0's held-out number and no smaller, and no number from it says anything about the arm until a run on the body
> does.

## 1. What it is

| | what | judged by |
|---|---|---|
| `src/sim.cho` | one cycle of what cancho-os does with a request, and what the servos then do | `tests/differential_sim.py`, 7 checks, and more with a real arm's episodes |
| `src/reach.cho` | the first task: the gripper to a point; `reset`, `step`, an observation, a reward, many at once | `tests/reach_check.py`, 7 checks |
| `tools/reach.cho` | four policies that are not learned, run on it | the same |

All three are pure but for the tool's arguments, console and heap (`authority/sim_driver.ceiling`,
`authority/reach.ceiling`): no bus, no file, no clock. A run is its arguments.

It is not cancho-os's `sim/servos.cho`, which is a servo bus for QEMU and answers that a joint is at its goal at once.

## 2. A cycle

A cycle is the kernel's (`arm.cycle_core` in cancho-os), 50 ms:

1. the pose is read, in ticks;
2. the request is judged from that pose by **`safety.approve`**, the same function the board calls, with the limits
   the joints' own spans give, the left arm's mount, no other arm, and a fresh request;
3. if it is approved, the goals (the request after the speed clamp) are written, in ticks. If it is refused nothing
   is written and the servos keep the goals they have;
4. each joint moves one cycle on.

Step 4 is stage 0's model, five whole numbers a joint, all arithmetic in quarter ticks: the joint goes to the goal
written `d` cycles before plus `o` ticks; further than `b` ticks from that, it moves `k` quarters of what is over
`b`, at most `v` ticks.

| joint | d | k | v | b | o |
|---|---|---|---|---|---|
| 1 | 3 | 4 | 12 | 3 | 0 |
| 2 | 3 | 3 | 12 | 3 | -3 |
| 3 | 3 | 4 | 12 | 10 | 12 |
| 4 | 3 | 2 | 16 | 3 | 0 |
| 5 | 3 | 2 | 16 | 6 | 0 |

The spans are the left arm's, as its servos answered `arm pose` on 2026-12-08. Another arm is other numbers, given
to the same functions.

## 3. Against the real arm

`tests/differential_sim.py build/sim_driver <episodes>` takes files cancho-os's `EPISODE.ELF` wrote on the
board. Run on 2026-12-09 on seven of the nine episodes of stage 0, with the tower the board has (section 5):

**The goals.** For every row, the simulator was given the reading and the request of the row and asked what the
kernel writes. 8,898 rows: the same goals as the board wrote, **tick for tick**, and the same rule on each of the
six refusals. The board is an aarch64 kernel and this a program on a Mac; the arithmetic is the same cancho.

**The motion.** Each plan was then run again in the simulator alone, from the episode's first reading, and its
readings held against the arm's one second after each change of a goal. The ratio is to the error of the model that
says a joint is at its goal at once; stage 0's pass is under 0.5.

| episode | cycles | box | worst joint's ratio | |
|---|---|---|---|---|
| W2 | 1,966 | working | 0.34 | the fit was made on it |
| W3 | 1,976 | working | 0.32 | the fit was made on it |
| W4 | 1,964 | working | **0.39** | held out |
| W1 | 566 | working | 0.60 | held out; short, 52 to 72 windows a joint |
| S4 | 1,932 | near rest | 0.64 | held out; stage 0 does not pass there either |

W4 is the number to read: over a hundred seconds with nothing of the arm but its first reading, every joint stays
under half of the at-once error. It is worse than stage 0's own 0.32 on the same episode, as it should be: there the
model was started again eight cycles before each window. Near the rest pose, where joints 2 and 3 stand at their
limits, the model is not good, and the task of section 4 begins there.

The episodes are not in this repository; whether they go in is the owner's to say.

## 4. The first task, and its baselines

An environment of `src/reach.cho` is seeded. `reset` puts the arm at its rest pose and draws a target: where the
gripper would be at a pose in stage 0's working box, so it can be reached. An **observation** is the five joints in
degrees and the target less the gripper in metres. An **action** is five numbers of -1 to 1: how far the request
moves in each joint this cycle, 4 degrees at 1; the request stays inside the box the board's episodes were allowed.
The **reward** of a cycle is minus the distance left in metres, and 0.1 less for a request the safety core refused.
It is **over** after 120 cycles (6 s), or at three refusals in a row, as an episode on the board. `step_all` runs
many at once.

`reach <policy> <seed> <envs>`, three seeds of 200 environments, with the board's safety core:

| policy | return | left at the end | within 1 cm | refused |
|---|---|---|---|---|
| `still` (asks for nothing) | -6.75 to -6.89 | 56 to 58 mm | 0 of 200 | 0 |
| `push` (the most, every joint, every cycle) | -10.16 to -10.31 | 100 to 102 mm | 0 | 0 |
| `random` | -4.64 to -4.96 | 37 to 41 mm | 2 to 4 | 814 to 835 |
| `scripted` (inverse kinematics from what is observed, every cycle) | -1.44 to -1.47 | 13 mm | 98 to 107 | 290 to 324 |

The reward asks for the reach: the three that are not trying earn a third of the scripted policy's or less, and end
near a target a twentieth as often. The scripted policy is a floor and no more: it is refused some three hundred
times in 200 episodes and half its episodes end more than a centimetre away, because the solver's answer for a
point is often a pose outside the box. A policy that learns the box should beat it.

2,000 environments at once ran 213,528 cycles in 1.9 s on one core of the trainer's machine: 113,000 cycles a second.

## 5. The tower

Until 2026-12-09 `safety.cho` here had the tower as lex-robot estimated it from a URDF (x -0.178, from z 0.73,
radius 6 cm). With it **the arm's own rest pose was `collision.tower`**: every environment ended at its third
cycle, and a real episode's first row was refused. It now has the tower as measured on this robot on 2026-12-05
(x -0.135, from z 0.76, radius 4 cm; cancho-os `docs/demo-arm.md`, section 9), the one the board has run since.

`tests/differential_safety.py` still runs lex-robot's collision code as its reference, on the measured tower in
place of that repository's estimate; the numbers are written in the test apart from `safety.cho`, and a `tower()`
put back at the estimate is one of `tests/mutate_safety.py`'s mutants. cancho-os's copy of `safety.cho` also has a
rule this one does not (`hot.board`), so the two files are still not the same file.

## 6. What this does not show

- That the simulator is the arm. One arm, one evening, one working box, one torque limit; stage 0's caveats are all
  this one's.
- Anything about load, temperature, the gripper or a second arm: the model has none of them.
- That a policy trained here reaches on the body. That is stage 1's run, with the owner at the power.
- A reward that was computed twice. The distance is `kinematics.forward`, which has its own differential; the
  judge here holds the baselines' order, not the arithmetic.
- The interface cancho-rl will finally want: its control track has not started (its design, 4b), and the shape here
  is that section's reading, in flat slices.

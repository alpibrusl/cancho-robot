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
| `tools/reach_env.cho` | the task behind a pipe, for a trainer that is another program (section 7) | `tests/reach_env_check.py`, 5 checks |

All are pure but for the tools' arguments, console and heap (`authority/sim_driver.ceiling`,
`authority/reach.ceiling`, `authority/reach_env.ceiling`): no bus, no file, no clock. A run is its arguments and,
for `reach_env`, the actions it is given.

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

| episode | cycles | box | worst joint's ratio, stage 0's model | the model now (section 8) |
|---|---|---|---|---|
| W2 | 1,966 | working | 0.34 | 0.52 |
| W3 | 1,976 | working | 0.32 | 0.42 |
| W4 | 1,964 | working | **0.39** | **0.52** |
| S4 | 1,932 | near rest | 0.64 | 0.64 |

W4 is held out by both fits. Over a hundred seconds with nothing of the arm but its first reading, stage 0's model
kept every joint under half of the at-once error; the model now, fitted for reaches, is just over it on small moves
one joint at a time, and stage 0's own criterion (eight cycles before each window) still passes at 0.22. The model
now was chosen because on reaches, every joint at once, it is the better one (section 8).

The episodes are not in this repository; whether they go in is the owner's to say.

## 4. The first task, and its baselines

An environment of `src/reach.cho` is seeded. `reset` puts the arm at its rest pose and draws a target: where the
gripper would be at a pose in stage 0's working box, so it can be reached. An **observation** is the five joints in
degrees and the target less the gripper in metres. An **action** is five numbers of -1 to 1: how far the request
moves in each joint this cycle, 4 degrees at 1; the request stays inside the box the board's episodes were allowed.
The **reward** of a cycle is minus the distance left in metres, and 0.1 less for a request the safety core refused.
It is **over** after 120 cycles (6 s), or at three refusals in a row, as an episode on the board; an episode that
ends on refusals is charged for the cycles it did not run as if the arm had stood still where it stopped, so that
ending early never pays (section 7 says how that was found). `step_all` runs many at once.

`reach <policy> <seed> <envs>`, three seeds of 200 environments:

| policy | return | left at the end | within 1 cm | refused |
|---|---|---|---|---|
| `still` (asks for nothing) | -6.75 to -6.89 | 56 to 58 mm | 0 of 200 | 0 |
| `push` (the most, every joint, every cycle) | -10.16 to -10.31 | 100 to 102 mm | 0 | 0 |
| `jam` (the least, every joint: refused from the first cycle) | -7.43 to -7.58 | 60 to 61 mm | 0 | 600 |
| `random` | -5.24 to -5.44 | 37 to 41 mm | 2 to 4 | 814 to 835 |
| `scripted` (inverse kinematics from what is observed, every cycle) | -2.15 to -2.22 | 13 mm | 98 to 107 | 290 to 324 |

The reward asks for the reach: the four that are not trying earn under two thirds of the scripted policy's, end
near a target a quarter as often or less, and being refused on purpose earns less than standing still. The scripted
policy is a floor and no more: it is refused some three hundred times in 200 episodes and half its episodes end more
than a centimetre away, because the solver's answer for a point is often a pose outside the box. A policy that
learns the box should beat it.

2,000 environments at once run about 210,000 cycles in 2 s on one core of the trainer's machine: over 100,000 cycles
a second.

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

## 7. A trainer in another program

`tools/reach_env.cho` is the task behind a pipe: `reach_env <envs> <seed>` prints each environment's observation,
reads one line of five actions an environment (thousandths, -1000 to 1000), answers the reward, whether it ended, the
safety core's rule and the distance left, and begins an ended environment again with the next seed not yet used.
Asked for nothing it gives `reach still`'s numbers to the digit, and pushing gives `reach push`'s
(`tests/reach_env_check.py`). From Python at 256 environments it runs about 84,000 steps a second.

cancho-rl's C1 (its `docs/design.md` section 49) trained a torch PPO reference through it. The first run found that
ending an episode on refusals paid better than reaching: a policy pushed joints 2 to 5 to their least, was refused
three times from the rest pose, and ended at its third cycle. The task now charges the cycles not run (section 4),
and `reach jam` is that policy as a baseline. On the fixed task both seeds end 8 mm from the target on average,
against inverse kinematics' 13 mm, within a centimetre about 140 times of 200 against about 100, and are never
refused. That is a policy in the simulator; what it does on the arm is cancho-os's T8 and T9.

Round 6 (cancho-os `docs/rounds.md`) adds a second place targets are drawn: `reach_env --basket` draws them over the
basket the arm stands in, where the gripper comes down on a target from above (`reach.in_basket`: the tips at x 14 to
16 cm, y -6 to -2 cm, z 10 to 17 cm, the gripper within 40 degrees of pointing down, nothing hit at the left mount),
and lets the request reach the wider box that holds rest, those poses and the way between. `--half` draws an odd
seed's target there and an even seed's as before, to the byte. Stage 0's environments are unchanged.
`tests/basket_check.py` holds `in_basket` and `clear_at_left` to numpy's arithmetic and the flags to their pipe.

## 8. Against the real arm on reaches, and the loop

`reach_real <episode> <targets> [--model M]` (`tools/reach_real.cho`) takes a reach episode and its targets and says,
at the cycle each target's requests end, how far the real gripper is from it, how far the simulator's is given the
same requests from the episode's first reading, and how far the two are apart. It calls the simulator and the
kinematics in its own process. Since 2026-12-15 it is the scorer cancho-os's training round uses; before that the
round ran `tests/reach_real.py`, the same in Python behind `sim_driver` (`where` and `solve` are the kinematics it and
cancho-rl's plan maker ask). The Python stays as the second implementation: `tests/reach_real_check.py` (seven checks,
in CI) holds the two byte for byte on twelve made-up episodes with two models, and on 48 episodes kept from the real
arm with three models the two outputs were equal, 144 of 144. Twenty faults put in the tool one at a time: nineteen
caught, and the one left (a file that cannot be read) is refused a line later as an episode without rows.

On 2026-12-09, 14 runs of six targets each on the real left arm, never refused. Stage 0's model put the simulated
gripper 5.7 mm from the real one on runs it had not seen. Fitted again with two of those runs added (`build/fit` of
cancho-os, W4 held out), the model now in `sim.left_model` puts it 3.2 to 3.7 mm away on the others.

That fit was one round of a loop: measure the policy on the arm, fit the model, train again on the simulator with it,
measure the new policy on the same targets. Round 1 by hand, on 24 targets: the policy trained on stage 0's model
ended 9.2 mm from them on the arm (14 within a centimetre), the one trained on this model 6.1 mm (21), inverse
kinematics 14.8 mm (8). cancho-os's `train/round.sh` is one round as a script, with a gate on each change. `reach_env`
takes a model as 25 numbers after its seed, so a candidate is trained on before it is put in the source.

All of it is open loop: the arm is given the policy's requests, it does not answer the arm. Closed loop is cancho-os's
T8.

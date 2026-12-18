<p align="center"><img src="docs/assets/cancho-robot-logo-256.png" alt="cancho-robot" width="200"></p>

# cancho-robot

**A robot arm controller whose authority you can check.** Research into driving the SO-101 arms of an [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) from [cancho](https://github.com/alpibrusl/cancho): the Feetech servo bus, calibration, kinematics and a safety core (workspace, joint limits, collisions, speed). The question it exists to answer: **can the compiler prove that the only thing able to move the arms is the safety core**, and that nothing else (a teleoperator, a learned policy, a second program) can reach the servo bus?

**Status: research. The left arm reaches targets through the safety core, run by [cancho-os](https://github.com/alpibrusl/cancho-os) on a Raspberry Pi 4.** What works, each with its setup and numbers in [`docs/research-log.md`](docs/research-log.md) or cancho-os's docs:

- **Reading the robot.** The bus at 1 Mbaud, the Feetech STS codec, and the whole robot read from the Raspberry Pi 5: 16 servos, 48,000 reads a side, 0 failures, ticks equal to scservo_sdk's. Calibration gives the degrees LeRobot reports. Both are held to differential and mutation tests in CI.
- **Kinematics and the safety core**, judged on recorded data: joint limits, a workspace with typed frames, capsule collisions with the tower, the tray and the other arm, and a speed clamp.
- **Moving the arm.** cancho-os uses this repository's code: its kernel imports the codec, kinematics and safety core, and its program `REACH.ELF` imports the policy. One function in the kernel builds a packet that writes, and the only goals it sends to the arm are the ones `safety.approve` wrote ([`docs/demo-arm.md`](https://github.com/alpibrusl/cancho-os/blob/main/docs/demo-arm.md)). In CI, every packet on a simulated bus is judged.
- **A policy that reaches.** It is trained in a simulator built from the arm's own motion ([`docs/sim.md`](docs/sim.md), training in torch through [cancho-rl](https://github.com/alpibrusl/cancho-rl)) and runs in cancho on the board (`src/policy.cho`), reading the arm every cycle. Round 5 ended **1.9 mm** from 48 targets on average, all 48 within 1 cm, by the servos' own readings ([`docs/rounds.md`](https://github.com/alpibrusl/cancho-os/blob/main/docs/rounds.md)).
- **A camera.** `tools/spot` finds a colour in a picture without keeping the picture. `tools/fitcam` finds where the camera is from where it saw a marker on the gripper. The camera above the arm is fitted to about 3 pixels, about 3 mm at the table, and a ruler agrees with the height it found ([`docs/camera-reach.md`](https://github.com/alpibrusl/cancho-os/blob/main/docs/camera-reach.md)). `tools/steer.sh` brings the open jaws round a marked thing by what the gripper's own camera sees, a stage at a time; with `tools/look-os.sh` the looks are cancho-os's own, taken and counted by the kernel of the board the camera is plugged into, and the arm has taken a bottle by its cap that way, lifted it and set it down ([`docs/gripper.md`](https://github.com/alpibrusl/cancho-os/blob/main/docs/gripper.md), sections 15 and 16). `tools/walk.sh` walks a kept way again, from the pose it begins at and no other: `taught/hover.walk` from rest to over the bottle, `taught/home.walk` from round the cap back to rest. `tools/pick.sh` is all of it on one word, with nobody asked between the motions: it goes down only on a mark that is one thing and stays still, the jaws close only when the last look found the mark where it was expected and the board says they hold, and without a steady mark it walks back to rest by itself. On the simulated arm it does the whole of it; on the real arm it has walked to over the bottle and back, and stopped there each time for want of light.

A side track puts an FPGA between the controller and the bus ([#31](https://github.com/alpibrusl/cancho-robot/issues/31), [`docs/fpga-integration.md`](docs/fpga-integration.md)). The plan is the epic, [cancho-robot#16](https://github.com/alpibrusl/cancho-robot/issues/16). Speed of progress is not a goal; a result, positive or negative, written down with its measurement, is.

## Why

The arms were first driven from Python, on top of [LeRobot](https://github.com/huggingface/lerobot). In two weeks of running them on real hardware, the defects that mattered were not about speed. They were about **authority**:

- two programs holding the same servo bus at once (a web UI and a recorder, each with its own idea of where the arm is);
- a safety check that every path was supposed to go through, and a recording path that did not;
- a workspace bound written in the robot's frame and checked in each arm's own frame, so a resting arm was "outside" its grant;
- a bus lock held for a whole move, which starved the recorder; and a re-entrant lock that let the same thread through a check meant to stop it;
- an inverse-kinematics solver that linearised around a stale pose and asked one joint for 140 degrees to move the gripper 1 cm.

Each was found by a person, on the robot, after the fact. cancho's linear ownership and capability-typed effects are built to turn exactly this class into compile errors: one owner of a bus, effects in the signature, frames as distinct types. This project tests that claim on a machine that can break things.

## Which buses

The authority report should say *which buses* the controller can touch. On cancho-os it does: the kernel reaches hardware only through capabilities bounded to exact register ranges, and the report the compiler derives lists them ([`docs/authority.txt`](https://github.com/alpibrusl/cancho-os/blob/main/docs/authority.txt)). On macOS or Linux, opening the serial port at 1 Mbaud needs `tcsetattr`, and on macOS the `IOSSIOSPEED` ioctl. Those are foreign calls, which the report lists symbol by symbol rather than device by device ([cancho#387](https://github.com/alpibrusl/cancho/issues/387)).

## Project page

[alpibrusl.github.io/cancho-robot](https://alpibrusl.github.io/cancho-robot/) (served from `docs/`).

## Contributing

Design before code, in `docs/design.md`, with claims measured; a gate is fixed before the code it judges and must be able to fail; a claim that turns out false is corrected in place. Hardware work has its own rules in the epic: read before write, an operator at the power for anything that moves, and no camera image in the repository.

## Licence

[EUPL-1.2](LICENSE).

---
venue: ICRA
year: 2025
repo: LehighBlimpGroup__BlimpSwarm
url: https://github.com/LehighBlimpGroup/BlimpSwarm
commit: 02da275
paper: "MochiSwarm: A Testbed for Robotic Micro-Blimps in Realistic Environments"
languages: C++ (Arduino, ESP32)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/Dockerfile.firmware, docker/compile_sketches.sh, docker/variants.sh, docker/patches/, docker/sitl/
base_image: python:3.11-slim-bookworm (demo), debian:bookworm-slim (firmware compile)
gpu_required: "no"
data: none (simulated blimp and camera written by us)
demo: "Unmodified sketches and controller classes compiled for the PC and flown on our own simulated blimp: control allocation, height and yaw steps, autonomous balloon pickup"
run_command: docker build -t blimpswarm:demo . && docker run --rm blimpswarm:demo
result: partial
result_detail: "None of the paper's results (Fig. 7 pickups, deliveries) can be tested without the blimps. The released control code runs on our simulated blimp (stand-in), wired by the labels printed on the authors' board: allocation fx rms error 0.004 (limit 0.02), height/yaw steps pass on 20/20 perturbed blimps, a balloon is picked up in 20/20 runs (limit 15). Our first version paired motors and servos by the numbers in the code and failed the allocation check; that was our wiring, not an error of the authors. ESP32 compile: 7 of 17 sketches as released, 12 with the missing Print.h restored"
fixes: "util/Print.h, removed from src/ but still included by 9 sketches, restored from extras/deprecated; Arduino core 2.0.17 and four undocumented libraries pinned; host stand-ins for the Arduino core, sensors, camera and radio; two optional patches (operator precedence in detected(), camera offset 11 instead of 12)"
image_size: 386 MB (demo), 2.71 GB (firmware compile)
build_minutes: 1 (demo), 4 (firmware)
work_minutes: 75
date: "2026-12-23"
---

## Summary

BlimpSwarm is the firmware of MochiSwarm, small helium blimps with two servos and two rotors, an ESP32S3 board and an optional camera board. The paper's experiments are flights with 1 to 8 real blimps. We have no blimp and no board, so **no result of the paper was reproduced or contradicted**.

What we did instead:

1. compiled all 17 example sketches for the ESP32S3;
2. compiled the unmodified sketches and `src/` for the PC and ran them in closed loop with a blimp that we simulate (a stand-in, not the authors' work);
3. compared the code with the control law in the paper.

The control code works in closed loop. Most sketches do not compile from a plain clone, because one header is missing. The result is `partial`: the authors' controller and state machine ran, on a stand-in, with no paper number to compare.

## Repository

- Paper: ICRA 2025, DOI 10.1109/ICRA55743.2025.11127424. We read the arXiv version, 2503.03077 (5 March 2025, titled "MochiSwarm: A testbed for robotic blimps in realistic environments"). The ICRA version is not open access and was not read.
- `src/`: robot classes, sensors, state machine, ESP-NOW radio. `examples/`: 17 sketches. `docs/`: parts, boards, install steps. License: GPL-3.0.
- The ground station (`LehighBlimpGroup/SwarmBase`) and the camera program (`LehighBlimpGroup/Blob-detection-and-Tracking`) are separate repositories. Until 2025 the ground station was in this one, in `swarmbase/`.
- There are no issues, open or closed. Eight pull requests and ten branches.

### Claims of the paper with numbers

| Claim | Where | Testable without the robot? |
| --- | --- | --- |
| Pickup attempts, 1 blimp, 1 to 6 balloons: 3, 5, 9, 9, 10, 9; successes 2, 2, 6, 5, 6, 7 | Fig. 7 (read from the plot) | No |
| Maximum number of attempts with 1, 2, 3, 4 blimps: 10, 19, 20, 28 | Fig. 7 (read from the plot) | No |
| Deliveries in 5 min: 4 blimps 2 of 8 and 3 of 12 balloons, 8 blimps 5 of 12 | Sec. V-B | No |
| Balloon detection at 10 Hz on the Nicla Vision | Sec. III-A | No, and the code is in another repository |
| Flight controller at 200 Hz | Sec. II-A | No (needs the board); the sketches set 250 Hz |
| 120 g net buoyancy, frame 18.7 g, cost $132.74 + $115 | Sec. II, Table I | No |

The paper gives no gains, mass, inertia, arm length or drag, and no tracking errors of the controller.

## Steps

### 1. Pass criteria, written before the first run

Saved with the simulator parameters before the first run. The criteria were not changed since; the simulator was changed twice (section 4):

- **P1 allocation**: 10,000 random commands through `FullBicopter::control()`; servo and motor PWM converted back to forces with equations (4)-(5) of the paper. RMS error of fx, fz at most 0.02 and of the torques at most 0.002, in command units.
- **P2 steps**: five steps in height and yaw, 40 s each. From 20 s on within 0.25 m and 10 degrees, overshoot at most 25 %. The nominal blimp and at least 18 of 20 perturbed blimps (parameters ±30 %, up to 5 g too light or too heavy) must pass.
- **P3 pickup**: one balloon, 300 s, 20 seeds. At least one pickup in at least 15 runs.

The demo passes only if all three pass. It cannot give `success`, because the blimp is a stand-in.

### 2. Compiling for the ESP32

arduino-cli 1.1.1, board XIAO ESP32S3, Arduino core 2.0.17. The docs name only the Arduino IDE and the board. They do not mention the core version, nor the four libraries: ESP32Servo 1.2.1, IBusBM 1.1.4, Adafruit BMP3XX 2.1.5, SparkFun BNO08x 1.0.6 (versions chosen by us). The ESP-NOW receive callback in `LLC_ESPNow.h` has the form used by core 2.x; core 3.x was not tried.

| Version | Sketches that compile |
| --- | --- |
| `main` (02da275), unchanged | 7 of 17 |
| `main` with `util/Print.h` restored | 12 of 17 |
| 63f91fa (5 March 2025), unchanged | 12 of 17 |

- `src/util/Print.h` was moved to `extras/deprecated` in fb91515 (17 September 2025), but nine sketches still include it, among them `MultiRobotBicopter`, the one named in Fig. 4 of the paper.
- With that file restored, five sketches still fail: `Bicopter3yaw` (`feedback_t` declared twice), `Bicopter4balloon` (`Niclasuite` instead of `NiclaSuite`), `BicopterReel` and `BicopterStateMachine` (`LevyWalk` not included; the second one also uses `goal_height`, which `nicla_t` does not have), `TestBaseCommESPNOW` (`util/data_types.h` does not exist).

### 3. Running the firmware on the PC

`docker/sitl` replaces the Arduino core, the sensor libraries, the radio and the storage with small stand-ins. The `.ino` files and `src/` are compiled unchanged, `setup()` and `loop()` run with a virtual clock, and preferences arrive as radio packets in the authors' format. The gains are the authors' own, from `swarmbase/Preferences.py` at commit 63f91fa, the day of the arXiv version.

Our assumptions, fixed before the first run:

- **Blimp**: equations (2)-(5) of the paper, with values of our own: 0.374 kg, added mass 0.187 kg, inertia 0.03/0.03/0.02 kg m², drag 0.15 N s/m, arm 0.10 m from the axis (the authors' preference `lx`) and 0.35 m below the centre of mass. Rotor force 35 g at full command, from `BLMotor.h`.
- **Camera**: ideal pinhole at 10 Hz with 5 % missed frames. Message format, grid and filter follow the authors' `perception_subsystem.py`. Position is sent mirrored, as from a camera mounted upside down; only then do the signs in `MoveToGoal.cpp` turn towards the target.
- **Wiring**: by the labels printed on the board, see "Wiring" below. This was not our first assumption.
- **Arm of `FullBicopter`** turned to face backwards, because the class negates fx while the authors' preferences are positive.
- **Pickup**: gondola within 0.5 m of the balloon centre in the state `ChargeGoal`. The paper's net and contact are not modelled.

### 4. Runs

- **Run 1**: P1 FAIL, P2 FAIL (10 of 20 perturbed blimps), P3 PASS (19 of 20). The P2 failures came from an error in our simulator: blimps that were too light rose while the firmware was still measuring its ground level. We now hold the blimp on the ground until the flight starts. This also changes the random sequence of P3. Criteria unchanged.
- **Runs 2 to 5**: identical, line by line (fixed seeds). P1 FAIL, P2 PASS, P3 PASS (16 of 20), result FAIL. P1 failed because we had paired motor 1 with servo 1 by the numbers in `RawBicopter.cpp`.
- **Runs after the wiring was corrected**: the board drawing shows another pairing, so we changed the simulated wiring. Criteria and all other parameters unchanged. P1, P2 and P3 PASS, twice with identical output. With `WIRING=numbers` the image still gives the numbers of runs 2 to 5.

This correction was made after we had seen the results. Its source is the authors' board design, not the outcome, but the reader should know the order.

## Result

```
[sitl]   fx rms 0.00415 max 0.01455
[sitl]   motors_exchanged_fx rms 0.17147
[sitl]   nominal ok, perturbed 20/20
[sitl]   MultiRobotBicopter  1 balloon(s): pickup in 20/20 runs, mean attempts 4.85, mean pickups 4.10
[sitl] P1 allocation: PASS
[sitl] P2 steps: PASS
[sitl] P3 pickup: PASS
[demo] RESULT: PASS (control code on a simulated blimp; the paper's flight results need the robots)
```

PASS refers to our own criteria on our own simulated blimp. It does not confirm a result of the paper.

### Wiring

In `FullBicopter.cpp:213-219` the angle of servo 1 belongs to `term1 - term2`, while the force of motor 1 is computed from `term1 + term2`, and the reverse for the other rotor. So the allocation is exact when motor 1 *of the code* sits next to servo 2 *of the code*, and wrong when it sits next to servo 1. The two cases agree only when both forces are equal, for example in hover.

The board design in `docs/figs` (`esp_board_front.pdf`, `.sch`, `.brd`) shows that the first case is the intended one:

| Label printed on the board | ESP32 pin | Name in `RawBicopter.cpp` |
| --- | --- | --- |
| servo1 (side L) | D0 | `SERVO1` |
| servo2 (side R) | D1 | `SERVO2` |
| motor1 (side L) | D10 | `THRUST2` |
| motor2 (side R) | D9 | `THRUST1` |

- With servo1 and motor1 of the board on the same arm, the released code is right.
- The motor numbers of the board and of the code are opposite. The README (line 36) says that strange turning while moving forward comes from "servo1 connected to motor2". This is right with the numbers of the board, and wrong with those of the code.
- `docs/` has no wiring table; the text of the linked assembly page covers the mechanical parts and does not say which connector to use (we did not look at its photos).
- We have not seen how the authors' blimps are wired.

### Pickup with variants of the code (reported only, 40 seeds, 300 s, simulated)

| Code | Runs with a pickup | Attempts per run | Pickups per run |
| --- | --- | --- | --- |
| Released | 40/40 | 4.55 | 3.92 |
| Patch 1, precedence in `detected()` | 40/40 | 5.22 | 3.70 |
| Patch 2, camera offset | 40/40 | 4.55 | 3.92 |
| Both patches | 40/40 | 4.45 | 4.15 |
| Released, motors paired by the numbers in the code | 30/40 | 4.58 | 1.45 |
| Released `DiffController` sketch | 40/40 | 7.35 | 7.25 |

`docker/variants.sh` prints this table. The two patches make no clear difference here. With a slow wind of 0.15 m/s the released code picks up a balloon in 18 of 20 runs.

### One blimp, more balloons (20 seeds; not a comparison)

| Balloons | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- |
| Paper, Fig. 7, attempts / pickups | 3 / 2 | 5 / 2 | 9 / 6 | 9 / 5 | 10 / 6 | 9 / 7 |
| Ours, released code | 4.9 / 4.1 | 5.0 / 4.1 | 5.5 / 4.5 | 5.3 / 4.3 | 5.3 / 4.5 | 6.0 / 4.6 |

The paper does not state how long a pickup test lasted, and our camera, contact and room are invented, so these numbers must not be read as a check of Fig. 7.

### Paper and code

| Topic | Paper | Code |
| --- | --- | --- |
| Yaw control | PD, eq. (7) | Cascade, equal to a PD with kR = kppyaw + kpyaw·kdyaw = 0.12 and kR,d = kdyaw + kddyaw = 0.075; error limited to 36 degrees |
| Height control | PD, eq. (6) | PD (kpz 0.9, kdz 1.2); an integral term exists, its gain is 0 |
| Gravity and buoyancy | Compensated, eq. (9) | Not compensated: a blimp 5 g off balance settles about 0.16 m away in our simulation |
| Rotation into the body frame, inertia terms | Eq. (9), (10) | Absent; an optional rotation (`rotateEn`) is off |
| Allocation | Eq. (11) | Same form. The signs printed in eq. (11) give the opposite torque of eq. (4)-(5); the servo angles in the code follow (4)-(5) |
| Forward force | Only when the target is close | Also while approaching (0.2), more when close (0.6) |
| Loop rate | 200 Hz | 250 Hz (4000 µs) |
| PWM | 50 Hz for all actuators | Servos 50 Hz, motors 55 and 58 Hz |
| States | Random Walk, PassThroughGoal | `LevyWalk`, `ChargeGoal` |

Other points in the code:

- `NiclaState.cpp:52`: `nicla_flag & DETECTED != hist->nicla_flag & DETECTED` lacks parentheses. It is true on every loop while the camera flag is 1 and never when it is 2, although the camera alternates 1 and 2 for new images.
- `MultiRobotBicopter.ino:42`: `niclaOffset = 11`, but the camera starts at 12 since the ultrasonic sensor was added (November 2024). The sketch reads the ultrasonic value as camera flags, and also sends shifted values to the ground station.
- The preferences `range_for_forward` and `brange_for_forward` have 17 and 18 characters. ESP32 storage (NVS) allows 15 ([ESP-IDF documentation](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32s3/api-reference/storage/nvs_flash.html)), so the values from the ground station would never be saved and the default 0.16 stays. We emulate this limit; it was not seen on a board.

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/LehighBlimpGroup__BlimpSwarm.git
cd LehighBlimpGroup__BlimpSwarm
docker build -t blimpswarm:demo .
docker run --rm blimpswarm:demo                                   # PASS, about 10 s
docker run --rm -e WIRING=numbers blimpswarm:demo                 # FAIL (P1), motors paired by the numbers in the code
docker run --rm -e SITL_BIN=/opt/sitl_patched blimpswarm:demo     # PASS, with docker/patches
docker run --rm blimpswarm:demo python3 /blimpswarm/docker/sitl/run_sitl.py --sweep
docker run --rm blimpswarm:demo bash /blimpswarm/docker/variants.sh

# compile every sketch for the ESP32S3 (about 1 GB of downloads)
docker build -f docker/Dockerfile.firmware -t blimpswarm:firmware .
docker run --rm -e AS_IS=1 blimpswarm:firmware                    # 7 of 17
docker run --rm blimpswarm:firmware                               # 12 of 17
```

## Limitations / notes

- The blimp, its sensors, the camera and the contact with the balloon are ours. A good or bad number here says something about the control code, not about MochiSwarm in flight.
- Not tested: several blimps together, the delivery through hoops, the radio, the timing on the ESP32, the detection algorithms (another repository), the ultrasonic wall avoidance (simulated as absent; the paper does not list that sensor).
- No emulator such as QEMU was tried: the PC build runs the same source, but not the ESP32 binary.
- With the arm of `FullBicopter` mounted the other way the results would differ.

## Reviewer note (2026-12-23)

- Result `partial` confirmed, as a borderline case: **no result of the paper was tested**. The released controller and state machine did run, but on a blimp simulated by us.
- **Correction.** An earlier version of this log called the rotor forces in `FullBicopter` swapped. The algebra was right, but it assumed that motor 1 of the code sits next to servo 1. The board drawing shows the opposite pairing, for which the released formula is exact. The claim and its patch were withdrawn.
- Confirmed in the source: the missing parentheses in `NiclaState.cpp:52`, the offset 11 against `NICLA_OFFSET` 12, the two names longer than 15 characters, and the sketches that include the missing `Print.h`.
- The compile counts (7, 12 and 12 of 17) and the reasons for the five other failures agree with the compiler output.
- The simulator was changed twice after a run: the blimp is held on the ground at the start (P2 from FAIL to PASS), and the wiring follows the board (P1 from FAIL to PASS). The criteria were not changed.

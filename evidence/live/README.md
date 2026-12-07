# Live run on the hosted sandbox, 2026-12-07

Everything here was produced by `scripts/live_evidence.sh` and `scripts/live_run.py` against the simulated AgiBot G2 in a Viam hosted sandbox (NVIDIA Isaac Sim, module `shannon:isaac-sim-linkbase`, fragment `agibot-g2-isaac-linkbase`), with module `shannon:agibot-g2-demo` 0.1.5 and empty service attributes. The run started at 16:48:54Z and ended at 17:09:22Z. Ids and addresses are replaced by `<id>` and `<address>`.

The images are Isaac Sim renders of AgiBot's G2 model, under CC BY-NC-SA 4.0 (see `NOTICE.md`).

## Files

- `<run>.json`: the command, the reply and how long it took to arrive, every still with its time and step, the base's track, the wall time, and the final `status`.
- `<run>.log`: the client's console: each step with the time it began.
- `<run>-NN.jpg`: `overview-cam` stills, 480 pixels wide. `key-*.jpg` are six of them at full size.
- `cmd-*.json` and `cmd-*.txt`: replies to `list`, `limits`, `status` before any run, and three refused commands.
- `stop-*`: the stop test.
- `knee-fall.json`, `knee-fall.jpg`: the fall that led to `sweep_deg`, on module 0.1.0.
- `final-joints.txt`: joint positions after `full-demo`. `left-at-home-joints.txt`, `key-left-at-home.jpg`: the robot as left at the end.

## Every routine

| Run | Command | Reply in | Steps | Wall time | Final state | Floor check | Stills |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `home` | `{"command": "run", "routine": "home"}` | 0.455 s | 1 | 3.2 s | done | passed | 3 (`home-*.jpg`) |
| `wave` | `{"command": "run", "routine": "wave"}` | 0.456 s | 9 | 53.3 s | done | passed | 24 (`wave-*.jpg`) |
| `look-around` | `{"command": "run", "routine": "look-around"}` | 0.464 s | 7 | 27.1 s | done | passed | 13 (`look-around-*.jpg`) |
| `bow` | `{"command": "run", "routine": "bow"}` | 0.505 s | 3 | 11.4 s | done | passed | 6 (`bow-*.jpg`) |
| `squat` | `{"command": "run", "routine": "squat"}` | 0.448 s | 4 | 36.2 s | done | passed | 16 (`squat-*.jpg`) |
| `reach` | `{"command": "run", "routine": "reach"}` | 0.413 s | 5 | 21.0 s | done | passed | 10 (`reach-*.jpg`) |
| `drive` | `{"command": "run", "routine": "drive"}` | 0.415 s | 8 | 34.1 s | done | passed | 28 (`drive-*.jpg`) |
| `home-after-stop` | `{"command": "home"}` | 0.531 s | 1 | 3.9 s | done | passed | 3 (`home-after-stop-*.jpg`) |
| `range-of-motion` | `{"command": "run", "routine": "range-of-motion", "speed": 1}` | 0.45 s | 72 | 434.7 s | done | passed | 44 (`range-of-motion-*.jpg`) |
| `full-demo` | `{"command": "run", "routine": "full-demo", "speed": 1}` | 0.455 s | 102 | 544.7 s | done | passed | 37 (`full-demo-*.jpg`) |

`range-of-motion` and `full-demo` ran at speed 1, the others at the default 0.5. Every `run` and `home` command returned in under 0.6 s, measured at the client over the internet.

Key stills: `key-wave.jpg` (forearm up, during wave in 1), `key-reach.jpg` (both arms forward), `key-squat-deepest.jpg` (`squat-07.jpg`, 15.4 s, the end of the first squat pose: torso joints 1 and 2 at their far ends), `key-squat-hips-forward.jpg` (`squat-09.jpg`, 20.2 s, the second squat pose: joint 3 at its far end), `key-knee-fall.jpg`, `key-left-at-home.jpg`.

Moves the service accepted on its own tolerance during `range-of-motion` (`notes` in `status`):

- left_arm joint 1: accepted up to 0.5 deg from the target in 1 moves; the limb had settled and the arm had not reported the move done

During `full-demo`:

- left_arm joint 1: accepted up to 0.5 deg from the target in 1 moves; the limb had settled and the arm had not reported the move done
- head joint 3: accepted up to 0.1 deg from the target in 3 moves; the limb had settled and the arm had not reported the move done
- left_arm joint 2: accepted up to 0.1 deg from the target in 1 moves; the limb had settled and the arm had not reported the move done
- torso joint 1: accepted up to 0.1 deg from the target in 2 moves; the limb had settled and the arm had not reported the move done
- left_arm joint 7: accepted up to 0.2 deg from the target in 1 moves; the limb had settled and the arm had not reported the move done
- right_arm joint 1: accepted up to 0.4 deg from the target in 1 moves; the limb had settled and the arm had not reported the move done

### range-of-motion: where each joint got

Sources: head kinematics, left_arm kinematics, right_arm kinematics, torso kinematics 

| Limb | Joint | End | Target (deg) | Reached (deg) | Off by (deg) | Note |
| --- | --- | --- | --- | --- | --- | --- |
| left_arm | 1 | min | -158.4 | -158.1 | +0.28 |  |
| left_arm | 1 | max | 158.4 | 158.6 | +0.16 |  |
| left_arm | 2 | min | -106.2 | -106.1 | +0.11 |  |
| left_arm | 2 | max | 106.2 | 106.3 | +0.07 |  |
| left_arm | 3 | min | -158.4 | -158.3 | +0.12 |  |
| left_arm | 3 | max | 158.4 | 158.4 | +0.04 |  |
| left_arm | 4 | min | -133.0 | -133.0 | -0.07 |  |
| left_arm | 4 | max | 48.0 | 47.9 | -0.09 |  |
| left_arm | 5 | min | -158.4 | -158.2 | +0.16 |  |
| left_arm | 5 | max | 158.4 | 158.4 | -0.03 |  |
| left_arm | 6 | min | -52.2 | -52.2 | +0.04 |  |
| left_arm | 6 | max | 52.2 | 52.2 | +0.01 |  |
| left_arm | 7 | min | -79.2 | -79.0 | +0.20 |  |
| left_arm | 7 | max | 79.2 | 79.3 | +0.05 |  |
| right_arm | 1 | min | -158.4 | -158.5 | -0.06 |  |
| right_arm | 1 | max | 158.4 | 158.2 | -0.17 |  |
| right_arm | 2 | min | -106.2 | -106.2 | +0.03 |  |
| right_arm | 2 | max | 106.2 | 106.2 | -0.01 |  |
| right_arm | 3 | min | -158.4 | -158.3 | +0.15 |  |
| right_arm | 3 | max | 158.4 | 158.3 | -0.09 |  |
| right_arm | 4 | min | -133.0 | -132.8 | +0.14 |  |
| right_arm | 4 | max | 48.0 | 48.0 | +0.03 |  |
| right_arm | 5 | min | -158.4 | -158.4 | +0.01 |  |
| right_arm | 5 | max | 158.4 | 158.4 | -0.05 |  |
| right_arm | 6 | min | -52.2 | -52.1 | +0.07 |  |
| right_arm | 6 | max | 52.2 | 52.2 | +0.03 |  |
| right_arm | 7 | min | -79.2 | -79.1 | +0.06 |  |
| right_arm | 7 | max | 79.2 | 79.2 | -0.02 |  |
| torso | 1 | min | -58.9 | -61.6 | -2.73 |  |
| torso | 1 | max | -3.1 | -0.8 | +2.26 |  |
| torso | 2 | min | 7.6 | 8.7 | +1.06 |  |
| torso | 2 | max | 75.0 | 75.2 | +0.25 | limited by sweep_deg: this joint sweeps 0 to 75 deg alone |
| torso | 3 | min | -60.0 | -60.0 | -0.02 | limited by sweep_deg: this joint sweeps -60 to 56 deg alone |
| torso | 3 | max | 51.1 | 51.1 | -0.03 |  |
| torso | 4 | min | -22.5 | -22.4 | +0.06 |  |
| torso | 4 | max | 22.5 | 22.4 | -0.06 |  |
| torso | 5 | min | -157.1 | -157.0 | +0.01 |  |
| torso | 5 | max | 157.1 | 157.0 | -0.03 |  |
| head | 1 | min | -40.3 | -40.2 | +0.03 |  |
| head | 1 | max | 40.3 | 40.3 | +0.01 |  |
| head | 2 | min | -7.8 | -7.7 | +0.05 |  |
| head | 2 | max | 7.8 | 7.7 | -0.08 |  |
| head | 3 | min | 0.5 | 0.5 | +0.02 |  |
| head | 3 | max | 28.4 | 28.5 | +0.05 |  |

Rows: 44. Largest difference between target and reached: 2.73 deg.

### full-demo: where each joint got

Sources: head kinematics, left_arm kinematics, right_arm kinematics, torso kinematics 

| Limb | Joint | End | Target (deg) | Reached (deg) | Off by (deg) | Note |
| --- | --- | --- | --- | --- | --- | --- |
| left_arm | 1 | min | -158.4 | -158.1 | +0.27 |  |
| left_arm | 1 | max | 158.4 | 158.5 | +0.14 |  |
| left_arm | 2 | min | -106.2 | -106.1 | +0.11 |  |
| left_arm | 2 | max | 106.2 | 106.3 | +0.07 |  |
| left_arm | 3 | min | -158.4 | -158.3 | +0.12 |  |
| left_arm | 3 | max | 158.4 | 158.4 | +0.04 |  |
| left_arm | 4 | min | -133.0 | -133.0 | -0.07 |  |
| left_arm | 4 | max | 48.0 | 47.8 | -0.11 |  |
| left_arm | 5 | min | -158.4 | -158.2 | +0.20 |  |
| left_arm | 5 | max | 158.4 | 158.5 | +0.08 |  |
| left_arm | 6 | min | -52.2 | -52.1 | +0.06 |  |
| left_arm | 6 | max | 52.2 | 52.2 | +0.01 |  |
| left_arm | 7 | min | -79.2 | -79.1 | +0.14 |  |
| left_arm | 7 | max | 79.2 | 79.3 | +0.05 |  |
| right_arm | 1 | min | -158.4 | -158.4 | -0.03 |  |
| right_arm | 1 | max | 158.4 | 158.2 | -0.16 |  |
| right_arm | 2 | min | -106.2 | -106.2 | +0.04 |  |
| right_arm | 2 | max | 106.2 | 106.2 | +0.01 |  |
| right_arm | 3 | min | -158.4 | -158.3 | +0.11 |  |
| right_arm | 3 | max | 158.4 | 158.4 | +0.02 |  |
| right_arm | 4 | min | -133.0 | -132.9 | +0.08 |  |
| right_arm | 4 | max | 48.0 | 47.9 | -0.01 |  |
| right_arm | 5 | min | -158.4 | -158.3 | +0.07 |  |
| right_arm | 5 | max | 158.4 | 158.4 | -0.04 |  |
| right_arm | 6 | min | -52.2 | -52.1 | +0.07 |  |
| right_arm | 6 | max | 52.2 | 52.2 | +0.03 |  |
| right_arm | 7 | min | -79.2 | -79.1 | +0.09 |  |
| right_arm | 7 | max | 79.2 | 79.2 | -0.02 |  |
| torso | 1 | min | -58.9 | -61.6 | -2.73 |  |
| torso | 1 | max | -3.1 | -0.8 | +2.26 |  |
| torso | 2 | min | 7.6 | 8.7 | +1.09 |  |
| torso | 2 | max | 75.0 | 75.3 | +0.25 | limited by sweep_deg: this joint sweeps 0 to 75 deg alone |
| torso | 3 | min | -60.0 | -60.0 | -0.02 | limited by sweep_deg: this joint sweeps -60 to 56 deg alone |
| torso | 3 | max | 51.1 | 51.1 | -0.03 |  |
| torso | 4 | min | -22.5 | -22.4 | +0.06 |  |
| torso | 4 | max | 22.5 | 22.5 | -0.03 |  |
| torso | 5 | min | -157.1 | -157.0 | +0.01 |  |
| torso | 5 | max | 157.1 | 157.0 | -0.01 |  |
| head | 1 | min | -40.3 | -40.2 | +0.03 |  |
| head | 1 | max | 40.3 | 40.2 | -0.05 |  |
| head | 2 | min | -7.8 | -7.7 | +0.05 |  |
| head | 2 | max | 7.8 | 7.7 | -0.08 |  |
| head | 3 | min | 0.5 | 0.5 | +0.02 |  |
| head | 3 | max | 28.4 | 28.5 | +0.04 |  |

Rows: 44. Largest difference between target and reached: 2.73 deg.

### drive: the base's track (from the `imu` movement sensor)

The robot faces east at its spawn pose, so forward is east and its right is south.

| Time | At | Heading (deg) | North (m) | East (m) |
| --- | --- | --- | --- | --- |
| 0.5 s | start of step 1: home | 0.3 | -0.006 | 0.01 |
| 2.0 s | start of step 2: drive forward 500 mm | 0.4 | -0.006 | 0.011 |
| 7.6 s | start of step 3: drive back 500 mm | 0.4 | 0.041 | 0.501 |
| 12.6 s | start of step 4: turn left 90 deg | -2.2 | -0.017 | 0.005 |
| 20.5 s | start of step 5: turn right 90 deg | 86.6 | 0.007 | 0.004 |
| 27.7 s | start of step 6: strafe right 250 mm | -3.1 | -0.012 | -0.001 |
| 30.3 s | start of step 7: strafe left 250 mm | -1.7 | -0.205 | -0.014 |
| 32.8 s | start of step 8: home | -3.0 | 0.005 | -0.004 |
| 34.1 s | after the routine | -3.0 | 0.004 | -0.004 |

After `full-demo` (which ran after six other routines without a reset) the base was 0.25 m north and 0.17 m east of its spawn point, heading 11 degrees. I then sent the world component `{"command": "reset"}`, which puts the robot back at its spawn pose, and `{"command": "home"}`.

## Stop mid-routine

1. `stop-1-run.json`: `{"command": "run", "routine": "wave"}`.
2. `stop-2-status-running.json`: `status` says `running`, step 2 of 9, `raise the right arm`.
3. `stop-3-stop.json`: `{"command": "stop"}` answers `stopped: true` and names the seven components the run had moved (the opening home step moves all of them).
4. `stop-4-status-after.json`: `status` says `stopped`, still at step 2, 3.8 s after the run began.
5. `stop-5-joints-a.txt` and `stop-6-joints-b.txt`: two reads of the joints a few seconds apart are identical: the right arm stands still part way up, joint 3 at 21.4 of 90 degrees.
6. `home-after-stop.json`: `{"command": "home"}` brings it back.

## What the offline tests cannot check, and how this run checked it

| Not testable against fakes | Checked here by |
| --- | --- |
| The module archive starts in the sandbox and viam-server builds the service with optional dependencies | The machine's log: module started and service built 3 s after the config was saved (0.1.0, 15:56:22Z) |
| The arms serve kinematics the service can read limits from | `cmd-limits.json`: all four limbs say `kinematics`; the values equal the G2 listing to 0.01 degree |
| A joint move through `MoveThroughJointPositions` reaches its target on the simulated arm | The `range-of-motion` table: 44 rows, target and reached |
| How fast the arm moves for a given `speed` | Wall times above: the 7,883 degrees of joint travel in `range-of-motion` at speed 1 took 435 s including settling, 18 degrees per second on average |
| The poses look like a wave, a bow, a squat and a reach, and nothing hits the floor | The stills |
| The base moves as asked | The base track table |
| `stop` halts a real move | The stop test |

## Found during the live work

Each of these was found on the sandbox, reproduced in a failing test, and then fixed (the red runs are in `evidence/tdd/`):

1. Module 0.1.0 sent one `MoveToJointPositions` per waypoint. The isaac-sim arm waits to settle on each, about 0.6 s, so a 316 degree sweep took 25 s. Now one `MoveThroughJointPositions` call per limb.
2. The isaac-sim arm applies one waypoint per simulator frame. The sandbox ran about 11 frames a second, so the arm streams at about 11 waypoints a second, not at its configured 50.
3. Torso joint 2 swept alone folded the robot onto the floor (`knee-fall.json`). Now `sweep_deg`, `squat` and the floor check.
4. With the right elbow folded to -133 degrees, the right shoulder joint settled 0.5 degrees off target and the isaac-sim arm failed the move after 30 s (`range-of-motion` failed at step 32 on 0.1.3). Now the service's own settle test.
5. A 250 mm strafe at 150 mm/s moved the base about 1 cm, because the wheels spend most of that time turning. Now `strafe_lead_s`; the same strafe moved 0.19 m.

Not fixed, for whoever looks after the simulated G2: `MoveStraight` and the timed strafe turn the base's heading by a few degrees (track table above), and over the 20 minutes of this run the base ended 0.3 m from its spawn point.

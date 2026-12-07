# Live check of module 0.1.6 on the hosted sandbox, 2026-12-07

Run after the review round, from 17:33:36Z to 17:42:34Z, on the same machine and sandbox session as the first run, with module `shannon:agibot-g2-demo` 0.1.6. Three checks, as the program manager asked. Ids and addresses are replaced.

## 1. Stop mid-wave, with times

`stop-test.json`, written by `scripts/live_run.py stoptest wave 5`. Times are UTC, read on the client.

| Time (UTC) | Call | Answered in | Result |
| --- | --- | --- | --- |
| 17:34:08.170 | `{"command": "run", "routine": "wave"}` | 0.449 s | run id 20261207T173408-2 |
| 17:34:13.621 | `{"command": "status"}` | 0.039 s | running |
| 17:34:13.660 | read the joints | | right arm [-0.32, -0.0, 34.34, -34.55, 0.11, -0.02, -0.02] |
| 17:34:14.042 | `{"command": "stop"}` | 0.213 s | stopped: true, failed: [] |
| 17:34:14.255 | `{"command": "status"}` | 0.036 s | stopped |
| 17:34:14.291 | read the joints | | right arm [-0.66, -0.0, 37.19, -37.51, 0.19, -0.05, -0.07] |
| 17:34:16.689 | read the joints | | right arm [-0.61, 0.0, 37.19, -37.5, 0.19, -0.05, -0.07] |
| 17:34:19.080 | read the joints | | right arm [-0.62, 0.0, 37.19, -37.5, 0.19, -0.05, -0.07] |

`stop` was sent at 17:34:14.042 and answered 0.213 s later with `stopped: true`, no failures, and the seven components the run had moved. The first joint read after it, at 17:34:14.291, has the right arm's joint 3 at 37.19 degrees of the 90 it was heading for; the reads 2.4 s and 4.8 s later have it at 37.19 again. Between the read before the stop (34.34 at 17:34:13.660) and the stop, the arm had moved 2.85 degrees.

## 2. The floor check refuses range-of-motion with `sweep_deg` opened

`floor-check-refusal.txt`. I set the service's attributes to `{"sweep_deg": {"torso": [null, null, null, null, null]}}`, sent `range-of-motion`, and set the attributes back to empty. The torso on this machine serves kinematics, so this is the check itself, not the gate for a torso without kinematics; that gate is tested offline only.

```
2026-12-07T17:34:39Z
service attributes: {"sweep_deg": {"torso": [null, null, null, null, null]}}
command: {"command": "run", "routine": "range-of-motion", "speed": 1}
grpclib.exceptions.GRPCError: (<Status.UNKNOWN: 2>, 'step 48 (torso joint 2 to near max (144.4 deg)) would bring the torso or head within 102 mm of the floor; the limit is min_clearance_mm = 300. Change the pose or sweep_deg, or set min_clearance_mm to 0 to turn the check off', None)
status afterward:
{"state": "idle", "routine": "", "run_id": "", "step": 0.0}
torso [-0.09, 0.02, -0.01, -0.01, -0.0] end [100.8, 0.0, 1033.0]
```

Nothing moved: the state stayed `idle` and the torso read zeros.

## 3. range-of-motion at speed 1

`range-of-motion.json`, `range-of-motion.log`, 30 stills. 72 steps in 437.0 s, `floor_check: passed`, final state `done_with_warnings`.

Warnings:

- torso joint 1 min: short. Target -58.9 deg, reached -61.7 deg (2.8 deg off), from -0.1 deg

That is the row the review pointed at: with the whole body leaning back 59 degrees, torso joint 1 sags 2.8 degrees past its target, to 0.3 degrees from its limit of -62.0. 43 of the 44 rows are not short. Torso joint 1 "max" (target -3.1) reached -0.8 degrees: 2.3 degrees off, inside the 2.5 degree tolerance, so it is not marked.

The robot was left at home (`left-at-home-joints.txt`). I did not reset the world this time, so the base is where range-of-motion left it.

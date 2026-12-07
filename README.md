# agibot-g2-demo

A Viam module with one generic service, `shannon:agibot-g2-demo:motion-demo`, that moves a simulated AgiBot G2 through demonstration routines. You start a routine with a DoCommand and watch the robot through its `overview-cam`.

It was written for the G2 that runs in NVIDIA Isaac Sim from [shannonbradshaw/agibot-g2-sim](https://github.com/shannonbradshaw/agibot-g2-sim). The service only uses the Viam arm, gripper and base APIs, so it runs on any machine whose parts have those APIs; the built-in poses are the G2's.

The module is private in the registry (organization namespace `shannon`).

## Add it to a machine

The machine needs the G2 components first, for example from the `agibot-g2-isaac` fragment. Then add this to the machine's JSON config, beside what is there:

```json
{
  "modules": [
    {
      "type": "registry",
      "name": "agibot-g2-demo",
      "module_id": "shannon:agibot-g2-demo",
      "version": "0.1.7"
    }
  ],
  "services": [
    {
      "name": "motion-demo",
      "api": "rdk:service:generic",
      "model": "shannon:agibot-g2-demo:motion-demo",
      "attributes": {}
    }
  ]
}
```

With empty attributes the service looks for the fragment's component names: `left-arm`, `right-arm`, `torso`, `head`, `left-gripper`, `right-gripper`, `base`. The module is one linux/amd64 binary and starts in about 3 seconds.

## DoCommands

Send each command to the `motion-demo` service as a DoCommand. `list`, `status` and `stop` answer from the service alone. `run`, `home` and `limits` first read each limb's joint positions and kinematics (about ten calls to the components, half a second on the hosted sandbox) and then return. `run` and `home` start the routine in the background and return a run id; follow it with `status`. A `stop` that arrives while a `run` is still reading the machine cancels that run.

List the routines:

```json
{"command": "list"}
```

Start a routine. `speed` (above 0, at most 1, default 0.5) and `margin` (0 or more, below 0.5, default 0.05) are optional. `margin` is the fraction of each joint's range kept clear of each limit: with 0.05, a joint that spans -100 to 100 degrees sweeps -90 to 90.

```json
{"command": "run", "routine": "range-of-motion", "speed": 0.5}
```

```json
{"command": "run", "routine": "wave"}
```

```json
{"command": "run", "routine": "look-around"}
```

```json
{"command": "run", "routine": "bow"}
```

```json
{"command": "run", "routine": "squat"}
```

```json
{"command": "run", "routine": "reach"}
```

```json
{"command": "run", "routine": "drive"}
```

```json
{"command": "run", "routine": "full-demo", "speed": 1, "margin": 0.05}
```

`run` answers with the run id and the number of steps:

```json
{"run_id": "20261207T162151-2", "routine": "wave", "steps": 9, "speed": 0.5, "margin": 0.05, "skipped": []}
```

`run` refuses to start while another routine runs; send `stop` first.

See what is running:

```json
{"command": "status"}
```

`status` answers with `state` (`idle`, `running`, `done`, `done_with_warnings`, `stopped`, `failed`, or `error` after a fault inside the service), `routine`, `run_id`, `step` and `steps`, `step_name`, `progress` (0 to 1), `last_error`, `elapsed_s`, `skipped`, `limits_source` (where each limb's joint limits came from), `floor_check`, `notes`, and `report`. After `range-of-motion`, `report` has one row per joint end: the limb, the joint number (from 1), `min` or `max`, the target and the angle the joint reached, in degrees, and `short`. A row is `short` when the joint ended more than `reach_tolerance_deg` from its target or covered less than half the way there. The short rows are repeated under `warnings`, and a routine with any of them ends `done_with_warnings`, not `done`.

Stop now. The service cancels the routine and calls Stop on every component the routine moved, all at once, each with 5 seconds to answer. The Stop calls go out as soon as the routine is cancelled, before its own call to the arm has returned. The reply lists the components that stopped under `components` and those that did not under `failed`, each with its error; `stopped` is `true` only if every one stopped.

```json
{"command": "stop"}
```

Go home: all limbs to the neutral pose (zero on every joint unless `home_deg` says otherwise), grippers open, base stopped. `home` takes an optional `speed`, and replaces a routine that is running.

```json
{"command": "home"}
```

Show each limb's joint limits and where they came from:

```json
{"command": "limits"}
```

## Routines

| Routine | What the robot does |
| --- | --- |
| `range-of-motion` | Each joint of each limb, one at a time, from home to near its minimum, near its maximum and back: left arm (7 joints), right arm (7), torso (5), head (3). Then each gripper closes and opens. 22 joints, 72 steps |
| `wave` | The right arm goes out to the side with the forearm up, and the elbow rocks the forearm out and in three times |
| `look-around` | The head turns left, turns right, nods down, then tilts to each side |
| `bow` | The torso bows forward (knees slightly forward, hips back), holds for a second, and straightens |
| `squat` | The torso's three pitch joints fold together, the body staying upright over the base, in two poses held for two seconds each: joints 1 and 2 at their far ends, then the hips forward with joint 3 at its far end. Then it stands up |
| `reach` | Both arms reach forward together to shoulder height, both grippers close and open, and the arms return |
| `drive` | The base drives forward 500 mm and back, turns left 90 degrees and right 90 degrees, then strafes right 250 mm and left 250 mm |
| `full-demo` | All of the above in that order, ending at home |
| `home` | The same as the `home` command |

Every routine starts by going home and ends at home. A routine that needs a part the machine does not have is refused with a message that names the part. `range-of-motion` and `full-demo` leave out what is missing and list it under `skipped`.

### Why two torso joints sweep a window

Torso joints 1, 2 and 3 are pitch joints stacked like an ankle, a knee and a hip. Joint 2 alone, swept from the upright home pose toward its 152 degree limit, folds the whole robot forward: on 2026-12-07 the simulated G2 ended face down on the floor with the joint stuck at 124 degrees (`evidence/live/knee-fall.jpg`). Joint 3 alone toward its -109 degree limit would throw the upper body backward past horizontal. The robot can only use the far ends of those joints together, as a squat.

So `range-of-motion` sweeps torso joint 2 from 0 to 75 degrees and joint 3 from -60 to 56 degrees, the values held without trouble on the simulated G2, and marks those rows in the report: `"note": "limited by sweep_deg: this joint sweeps 0 to 75 deg alone"`. The `squat` routine then takes joint 1 to -59 and joint 2 to 144 degrees together (joint 3 at -85 keeps the body upright), and from there brings the hips forward so that joint 3 reaches -101 degrees. Between the two routines every torso joint reaches near both of its limits.

To change the windows, set `sweep_deg` for the limb: one `[min, max]` per joint, or `null` for a joint that sweeps its whole range. A limb named in `sweep_deg` replaces the built-in windows for that limb. A window only narrows a sweep: the service cuts it to the joint's limits and margin, and refuses a window that lies wholly outside the joint's limits. This removes both windows:

```json
{"sweep_deg": {"torso": [null, null, null, null, null]}}
```

With the windows removed, `range-of-motion` plans the knee to 144 degrees and the floor check below refuses it, whether or not the torso serves kinematics.

### Floor check

Before a routine moves, the service walks the torso through every step with the torso's own kinematic model, eight points per step, and refuses the routine if either of two points would come within `min_clearance_mm` (default 300) of the floor: the origin of the torso's end frame, and the top of the head (`torso_top_mm` along that frame's z axis). The error names the step. `run` and `status` then show `"floor_check": "passed"`.

This is a height check at those two points. It does not look at the knees, the hips or the arms, and it is not a balance check: a pose can pass and still tip a robot whose base is lighter than the simulated G2's.

When the torso component serves no kinematics (the torso on `viam-labs:isaac-sim` 0.0.7-rc4), the check cannot run. The service then lets the torso go only where it was held on the simulated G2:

- A target that moves one torso joint away from the built-in home (all zeros) must keep that joint inside its built-in window (joint 2 from 0 to 75 degrees, joint 3 from -60 to 56). Each window was measured with that joint moving alone.
- A target that moves more than one torso joint must be a built-in pose as shipped: `bow`, `squat` or `squat_hip`, at whatever `margin` the command set. A `bow`, `squat` or `home_deg` pose from config that combines torso joints is refused.

The error names the step and the joints. Otherwise `floor_check` says `skipped (no kinematics), plan within safe windows`. Opening `sweep_deg` does not open this gate: it uses the built-in windows.

The built-in windows come from the model listing. With `model_listing` set to `""` there are none, and a torso without kinematics (which then needs `limits_deg`) is not gated at all: `floor_check` says `skipped (no kinematics, and no measured-safe windows for this robot)` and the routine runs. That is meant for robots other than the G2; on a G2 it removes the protection.

Setting `min_clearance_mm` to 0 turns all of this off, and `floor_check` says `off`.

## Joint limits

Joint limits come from the robot model, in this order for each limb:

1. `limits_deg` in the service config, for the joints it names.
2. The limb's own kinematics (`GetKinematics` on the arm component). The service reads each joint's limits from the model the component serves.
3. The G2 listing shipped in the module (`motiondemo/data/g2_crsb_omnipicker.limits.json`), for a limb whose component serves no kinematics. On `viam-labs:isaac-sim` 0.0.7-rc4 that is the torso.

`{"command": "limits"}` and `status` say which source each limb used: `kinematics`, `listing:g2_crsb_omnipicker`, `config`, or for example `kinematics+config`.

## Speed

`speed` scales three maximums: `max_joint_deg_s` for joints, `max_base_mm_s` and `max_base_deg_s` for the base.

A joint move is one `MoveThroughJointPositions` call per limb: a straight line in joint space, cut into waypoints `speed x max_joint_deg_s / waypoint_hz` degrees apart, with the same speed in the call's velocity option. With the defaults that is 2 degrees per waypoint at speed 1, the largest step the isaac-sim arm takes per waypoint. How fast that is in degrees per second depends on how fast the arm applies waypoints. On the hosted sandbox on 2026-12-07 the simulator ran about 11 frames a second, and `range-of-motion` at speed 1 averaged 18 degrees per second including the time each joint takes to settle: 7 minutes 15 seconds for the routine, and 9 minutes 5 seconds for `full-demo` (see `evidence/live/README.md`). Limbs that move in the same step get the same number of waypoints and arrive together.

## Configuration

Every attribute is optional.

| Attribute | Default | Meaning |
| --- | --- | --- |
| `left_arm`, `right_arm`, `torso`, `head` | `left-arm`, `right-arm`, `torso`, `head` | Names of the arm components. Set one to `""` if the machine has no such part |
| `left_gripper`, `right_gripper` | `left-gripper`, `right-gripper` | Names of the gripper components |
| `base` | `base` | Name of the base component |
| `limits_deg` | none | Joint limit overrides per limb: one `[min, max]` in degrees per joint, or `null` to keep the model's value. Example: `{"head": [[-30, 30], null, null]}` |
| `sweep_deg` | torso joints 2 and 3, see above | `range-of-motion` windows per limb, same form as `limits_deg` |
| `home_deg` | zeros | The neutral pose per limb, in degrees. Example: `{"head": [0, 0, 10]}` |
| `poses` | built in | Replaces a routine pose: pose name, then limb, then degrees. Pose names: `wave_up`, `wave_out`, `wave_in`, `look_left`, `look_right`, `look_down`, `tilt_left`, `tilt_right`, `bow`, `squat`, `squat_hip`, `reach`. A value outside a joint's limits is moved inside them |
| `model_listing` | `g2_crsb_omnipicker` | The listing used for limits when a limb serves no kinematics, and for the default `sweep_deg`. `""` for none |
| `max_joint_deg_s` | 100 | Joint speed at speed 1 |
| `waypoint_hz` | 50 | The rate the arms are expected to apply waypoints at |
| `reach_tolerance_deg` | 2.5 | How close to its target the service accepts a limb that has stopped moving while the arm has not reported the move done |
| `max_base_mm_s` | 300 | Base speed at speed 1 |
| `max_base_deg_s` | 45 | Base turn rate at speed 1 |
| `default_speed` | 0.5 | `speed` when a command gives none |
| `default_margin` | 0.05 | `margin` when a command gives none |
| `base_strafe` | true | Whether `drive` strafes. Set false for a base that cannot move sideways |
| `strafe_lead_s` | 0.8 | Extra time a strafe holds its velocity, for a swerve base's wheels to turn sideways before the base moves |
| `drive_distance_mm` | 500 | How far `drive` goes forward and back; it strafes half of this |
| `drive_angle_deg` | 90 | How far `drive` turns each way |
| `min_clearance_mm` | 300 | The floor check's limit; 0 turns the check off |
| `torso_top_mm` | 750 | Height of the top of the head above the torso's end frame |
| `floor_z_mm` | -40 | Height of the floor in the torso's frame |

The components are optional dependencies: the service builds on a machine that lacks some of them.

## Things to know

- The Viam base API has no sideways move of a set distance. `drive` strafes by holding a sideways velocity for distance divided by speed, plus `strafe_lead_s` for the wheels to turn sideways, and then stopping. The distance covered is approximate.
- On the simulated G2 the base's heading was 3 degrees off after a `drive` (the track is in `evidence/live/README.md`). The service does not correct it.
- `stop` and a failed move leave the limbs where they are. Send `home` to return.
- The service has its own test for "the limb is there": every joint within `reach_tolerance_deg` of the target and still for 1.5 seconds. On the simulated G2 a shoulder joint settles 0.5 degrees off its target when the elbow is folded, just outside the isaac-sim arm's own tolerance, and the arm would fail the move after 30 seconds. The service accepts such a step and says so under `notes` in `status`.
- An arm move that ends outside that tolerance (something in the way) fails after the arm's own timeout, 30 seconds on isaac-sim. `status` then shows `failed` with the arm's message, and the service stops the components it moved; a component that does not stop is named in `last_error`.

## Develop

```sh
make test     # go vet and every test with the race detector; no network or hardware
make lint     # gofmt check
make module   # builds bin/agibot-g2-demo for linux/amd64 and module.tar.gz
```

All tests run against fake arms, grippers and a fake base. What they cannot check, and how the live run checked it, is in `evidence/live/README.md`.

Upload a version (private): `viam module upload --version <x.y.z> --platform linux/amd64 --upload module.tar.gz`.

`scripts/build_limits.py` rebuilds the limits listing from a checkout of agibot-g2-sim. `scripts/live_run.py` is the client that ran the routines on the sandbox, and `scripts/live_evidence.sh` the sequence that saved the evidence.

## License

Code and prose: MIT ([LICENSE](LICENSE)). The joint limits listing and the camera images of the G2 come from AgiBot's robot files and are under CC BY-NC-SA 4.0 with credit to AgiBot: see [NOTICE.md](NOTICE.md). This repository holds no AgiBot robot files.

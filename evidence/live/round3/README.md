# Smoke check of module 0.1.7 on the hosted sandbox, 2026-12-07

Same machine and sandbox session, 17:55:25Z to 17:56:10Z, after the round 3 changes. `smoke.txt` is the client's output; `stop-test.json` has every call with its times.

- `list` answered with the nine routines.
- `{"command": "run", "routine": "wave"}` at 17:55:50.164Z, answered in 0.497 s.
- `{"command": "stop"}` at 17:55:55.110Z, answered in 0.203 s with `stopped: true`. The right arm's joint 3 read 26.23 degrees 0.24 s after the stop was sent and 26.22 degrees 2.6 s and 4.9 s after; it was at 23.4 and moving 0.4 s before.
- `home` afterward ended `done` in 4.7 s, and the right arm read back at home.

Nothing else was run on 0.1.7. The gate for a torso without kinematics, which round 3 changed, cannot be exercised on this machine: its torso serves kinematics.

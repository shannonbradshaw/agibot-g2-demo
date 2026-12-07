# Mutation checks

A sample of the code was undone, one line at a time, to see that a test fails. Run on 2026-12-07 at commit `095b7fc`; each line was restored afterward.

| Line undone | Tests that failed |
| --- | --- |
| `demo.go`: stop the moved components after a failed move | 1 |
| `limits.go`: the margin in `Limit.Near` | 4 |
| `run.go`: speed in the waypoint spacing | 4 |
| `demo.go`: refuse `run` while a routine runs | 1 |
| `limits.go`: the listing fallback | 7 |
| `run.go`: stop the base after a strafe | 1 |

## Round 2 (2026-12-07, after the review on program-ops#98)

The reviewer found four changes to the safety checks that passed all 63 tests. With the round 2 tests each one fails:

| Line changed | Test that now fails |
| --- | --- |
| `demo.go`: the floor check without the head-top point | `TestTheFloorCheckLooksAtTheHeadAndComparesWithTheLimit` |
| `demo.go`: the floor check at the end of each step only | `TestTheFloorCheckLooksAlongAStepNotOnlyAtItsEnd` |
| `demo.go`: clearance compared with 0, not `min_clearance_mm` | both of the above |
| `run.go`: the settle test without its stillness condition | `TestExecuteDoesNotAcceptALimbStillMovingInsideTheTolerance` |

## Round 3 (2026-12-07, after the re-review)

The re-review found two more changes that passed the suite, both in code that was correct. Each now fails a test, and so does undoing the round 3 change to `stop`:

| Line changed | Test that now fails |
| --- | --- |
| `demo.go`: the no-kinematics gate ignoring torso joint 3's window | `TestWithoutTorsoKinematicsJointThreeAloneIsHeldToItsWindow` |
| `plan.go`: a window that overlaps the limits not cut to the margin | `TestASweepWindowInsideTheMarginBandIsCutToTheMargin` |
| `demo.go`: Stop sent only after the routine's goroutine has ended | `TestStopSendsStopBeforeTheRoutinesArmCallHasReturned` |

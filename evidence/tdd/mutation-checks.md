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

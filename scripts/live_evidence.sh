#!/bin/sh
# Runs every command and routine on a live machine and saves replies, timings
# and stills. Run from the repository root. Args: outdir. Environment: see
# scripts/live_run.py.
OUT=$1; mkdir -p $OUT
do_cmd() { python3 scripts/live_run.py do "$2" 2>&1 | grep -v "viam.rpc" > $OUT/$1.json; }
do_cmd cmd-list '{"command":"list"}'
do_cmd cmd-limits '{"command":"limits"}'
do_cmd cmd-status-idle '{"command":"status"}'
do_cmd cmd-bad-routine '{"command":"run","routine":"moonwalk"}'
do_cmd cmd-bad-speed '{"command":"run","routine":"wave","speed":3}'
do_cmd cmd-bad-command '{"command":"dance"}'
for r in home wave look-around bow squat reach; do
  python3 -u scripts/live_run.py watch "{\"command\":\"run\",\"routine\":\"$r\"}" $OUT $r 2 2>&1 | grep -v "viam.rpc" > $OUT/$r.log
done
python3 -u scripts/live_run.py watch '{"command":"run","routine":"drive"}' $OUT drive 1 2>&1 | grep -v "viam.rpc" > $OUT/drive.log
# stop mid-routine: start wave, stop after 6 s
python3 scripts/live_run.py do '{"command":"run","routine":"wave"}' 2>&1 | grep -v "viam.rpc" > $OUT/stop-1-run.json
python3 scripts/live_run.py do '{"command":"status"}' 2>&1 | grep -v "viam.rpc" > $OUT/stop-2-status-running.json
python3 scripts/live_run.py do '{"command":"stop"}' 2>&1 | grep -v "viam.rpc" > $OUT/stop-3-stop.json
python3 scripts/live_run.py do '{"command":"status"}' 2>&1 | grep -v "viam.rpc" > $OUT/stop-4-status-after.json
python3 scripts/live_run.py joints 2>&1 | grep -v "viam.rpc" > $OUT/stop-5-joints-a.txt
python3 scripts/live_run.py joints 2>&1 | grep -v "viam.rpc" > $OUT/stop-6-joints-b.txt
python3 scripts/live_run.py still $OUT/stop-7-still > /dev/null 2>&1
python3 -u scripts/live_run.py watch '{"command":"home"}' $OUT home-after-stop 2 2>&1 | grep -v "viam.rpc" > $OUT/home-after-stop.log
python3 -u scripts/live_run.py watch '{"command":"run","routine":"range-of-motion","speed":1}' $OUT range-of-motion 10 2>&1 | grep -v "viam.rpc" > $OUT/range-of-motion.log
python3 -u scripts/live_run.py watch '{"command":"run","routine":"full-demo","speed":1}' $OUT full-demo 15 2>&1 | grep -v "viam.rpc" > $OUT/full-demo.log
python3 scripts/live_run.py joints 2>&1 | grep -v "viam.rpc" > $OUT/final-joints.txt
echo done > $OUT/DONE

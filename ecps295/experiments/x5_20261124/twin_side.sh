#!/bin/bash
# runs the fast-twin side jobs one after another, 2 niced procs; STOP_TWIN file stops before the next mode
cd ~/sim/wt/x5c/ecps295; export TWIN_V3=half PYTHONPATH=../src:.
for m in speed shuffle; do
  [ -f ~/sim/x5/STOP_TWIN ] && break
  echo "$(date +%F\ %T) twin $m start" >> ~/sim/x5/chain.log
  nice -n 19 ~/miniconda3/envs/flydrones/bin/python ~/sim/x5/twin_sweep.py $m 2 >> ~/sim/x5/twin_side.log 2>&1
  echo "$(date +%F\ %T) twin $m end" >> ~/sim/x5/chain.log
done

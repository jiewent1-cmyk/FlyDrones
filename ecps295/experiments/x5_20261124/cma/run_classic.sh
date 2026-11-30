#!/bin/bash
# CMA-ES tuning of the classical baseline on the calibrated fast twin (v3 half, tf10), same fitness (v6) and shield as N3 round 4.
# usage: run_classic.sh <cma seed> [procs=3]     output: ~/sim/wt/x5c/ecps295/rl/out/x5c_s<seed>
cd ~/sim/wt/x5c/ecps295
export PYTHONPATH=../src:. TWIN_V3=half
nice -n 19 ~/miniconda3/envs/flydrones/bin/python -m rl.cmaes_run --run x5c_s$1 --arm classic --space classic --shield s7_w2map --fitness v6 \
  --base minifly/v4.yaml --nav flow --flow dr3:tf10 --lowbox-frac 0.5 --gens 20 --k 16 --popsize 14 --seconds 90 --procs ${2:-3} --cma-seed $1

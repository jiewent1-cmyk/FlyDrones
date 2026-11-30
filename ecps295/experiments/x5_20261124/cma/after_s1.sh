#!/bin/bash
# seed 2 starts when seed 1 has finished (two seeds at once pushed the load to 40 and Gazebo RTF to 0.27)
cd ~/sim/x5/cma
while pgrep -f "[r]un x5c_s1 " > /dev/null; do sleep 120; done
bash run_classic.sh 2 3 > cma_s2.out 2>&1

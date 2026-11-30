#!/bin/bash
# x5 campaign: runs the queues listed in ~/sim/x5/queue.list one after another ("<name> [instances]" per line; lines can
# be appended while it runs). Ends at a line "END" or when ~/sim/x5/STOP exists. Progress: ~/sim/x5/chain.log
cd ~/sim/x5; touch queue.done
while true; do
  [ -f STOP ] && { echo "$(date +%F\ %T) chain stopped by STOP file" >> chain.log; exit 0; }
  line=$(grep -v '^\s*\(#\|$\)' queue.list | grep -v -x -F -f queue.done | head -1)
  [ -z "$line" ] && { sleep 60; continue; }
  [ "$line" = END ] && { echo "$(date +%F\ %T) chain END" >> chain.log; exit 0; }
  bash runq.sh $line > out_${line%% *}.txt 2>&1
  echo "$line" >> queue.done
done

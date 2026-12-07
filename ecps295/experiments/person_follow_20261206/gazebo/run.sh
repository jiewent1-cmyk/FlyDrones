#!/bin/bash
# person-follow study (2026-12-06). usage: run.sh <name> [instances=3]   (reads ~/sim/person/<name>.txt)
# line: <tag> <world> <variant> <seed> <scenario> <run_g4 args...>.  Summary lines: ~/sim/runs/matrix_<name>.log
name=$1; N=${2:-3}
cd ~/sim/person; source env.sh
free_gb=$(df -BG --output=avail ~ | tail -1 | tr -dc 0-9)
[ "$free_gb" -lt 6 ] && { echo "$(date +%F\ %T) $name NOT started: only $free_gb GB free" >> batch.log; exit 1; }
LOG=~/sim/runs/matrix_$name.log; rm -f $LOG
echo "$(date +%F\ %T) $name start ($(grep -vc "^\s*\(#\|$\)" $name.txt) lines, $N instances, $free_gb GB free)" >> batch.log
bash $E/scripts/person/run_matrix_par_person.sh $name.txt $LOG $N
awk "{print \$1}" $name.txt | while read -r t; do
  d=~/sim/runs/$t; [ -d $d ] || continue
  rm -rf $d/models $d/eeprom.bin $d/gz.log $d/terrain $d/logs 2>/dev/null
done
echo "$(date +%F\ %T) $name finished: $(grep -vc "^DONE" $LOG) results, $(grep -c " FAILED " $LOG) failed" >> batch.log

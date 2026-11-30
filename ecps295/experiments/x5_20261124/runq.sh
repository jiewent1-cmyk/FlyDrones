#!/bin/bash
# x5 campaign queue runner (2026-11-24). usage: runq.sh <name> [instances=3]   (reads ~/sim/x5/<name>.txt, optional ~/sim/x5/<name>.env)
# Runs one matrix through the worktree's parallel runner, then failed lines once more on one instance, then prunes the
# bulky per-run files (model copies, eeprom, Gazebo log) so 5 days of runs fit on the disk. Summary: ~/sim/runs/matrix_<name>.log
# Stop file: touch ~/sim/x5/STOP -> the queue does not start (a running batch is not interrupted).
name=$1; N=${2:-3}
cd ~/sim/x5; source env.sh
[ -f $name.env ] && source ./$name.env
[ -f STOP ] && { echo "$(date +%F\ %T) $name skipped (STOP)" >> chain.log; exit 0; }
free_gb=$(df -BG --output=avail ~ | tail -1 | tr -dc 0-9)
[ "$free_gb" -lt 8 ] && { echo "$(date +%F\ %T) $name NOT started: only $free_gb GB free" >> chain.log; exit 1; }
LOG=~/sim/runs/matrix_$name.log
echo "$(date +%F\ %T) $name start ($(grep -vc '^\s*\(#\|$\)' $name.txt) lines, $N instances, $free_gb GB free)" >> chain.log
# resume: skip tags that already have a result line
if [ -f $LOG ]; then
  grep -v "^DONE" $LOG | grep -v " FAILED " > $LOG.keep; awk '{print $1}' $LOG.keep > $name.done
  grep -v -w -F -f $name.done $name.txt > $name.todo; mv $LOG.keep $LOG
else cp $name.txt $name.todo; fi
bash $E/scripts/trk/run_matrix_par_trk.sh $name.todo $LOG $N
# validity (found 2026-11-24): below RTF ~0.3 the wall-clock guard of run_g4 cuts the flight short and the wall-clock
# watchdogs (camera / height source stale, brain stalled) fire; such runs are marked FAILED and repeated with the others
/usr/bin/python3 - $name.txt $LOG <<'PY'
import json, os, re, sys
want = {l.split()[0]: float(re.search(r"--seconds (\S+)", l).group(1)) for l in open(sys.argv[1]) if l.strip() and not l.startswith("#")}
out = []
for line in open(sys.argv[2]):
    tag = line.split()[0] if line.strip() else ""
    if tag in want and " FAILED " not in line:
        try:
            j = json.load(open(os.path.expanduser(f"~/sim/runs/{tag}/run.json")))
            stale = [e[1] for e in j.get("watchdog_events", []) if "stale" in e[1] or "stalled" in e[1]]
            if j.get("simclock") and j.get("sim_s", 0) < 0.95 * want[tag]:
                line = f"{tag} FAILED invalid: sim_s {j.get('sim_s')} of {want[tag]}\n"
            elif stale and not j.get("fc_land") and "frozen" not in tag:
                line = f"{tag} FAILED invalid: wall-clock watchdog under load ({stale[0]})\n"
        except Exception as e:
            line = f"{tag} FAILED {e!r}\n"
    out.append(line)
open(sys.argv[2], "w").writelines(out)
PY
# one retry of failed lines (take-off failures, port clashes), single instance
grep " FAILED " $LOG | awk '{print $1}' > $name.failed
if [ -s $name.failed ]; then
  grep -w -F -f $name.failed $name.txt > $name.retry
  grep -v " FAILED " $LOG | grep -v "^DONE" > $LOG.keep; mv $LOG.keep $LOG
  bash $E/scripts/trk/run_matrix_par_trk.sh $name.retry $LOG 2
fi
# prune bulky files of this batch's runs (keep run.json, run.csv, exp.log, rtf.log, params.log, dataflash logs gzipped)
awk '{print $1}' $name.txt | while read -r t; do
  d=~/sim/runs/$t; [ -d $d ] || continue
  rm -rf $d/models $d/eeprom.bin $d/gz.log $d/terrain 2>/dev/null
  find $d -name "*.BIN" -size +1k -exec gzip -f {} + 2>/dev/null
done
echo "$(date +%F\ %T) $name finished: $(grep -vc '^DONE' $LOG) results, $(grep -c ' FAILED ' $LOG) failed" >> chain.log

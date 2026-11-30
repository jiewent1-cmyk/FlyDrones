#!/bin/bash
cd ~/sim/x5; source env.sh
INST=3 bash $E/scripts/trk/run_matrix_trk.sh qc0a.txt ~/sim/runs/matrix_qc0a.log

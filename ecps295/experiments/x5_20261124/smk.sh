#!/bin/bash
cd ~/sim/x5; source env.sh
bash $E/scripts/trk/run_matrix_par_trk.sh smk.txt ~/sim/runs/matrix_x5smk.log 3

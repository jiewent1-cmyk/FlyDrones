#!/bin/bash
# usage: still.sh <world without .sdf> <out dir> <bearings>   static detector sweep (no SITL)
W=$1; OUT=$2; B=$3
E=~/sim/wt/person/ecps295; G=$E/gazebo
cd ~/sim/person/try
export GZ_VERSION=harmonic GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/sim/ardupilot_gazebo/build
export GZ_SIM_RESOURCE_PATH=$G/models:$G/worlds:$HOME/sim/person/worlds:$HOME/sim/ardupilot_gazebo/models:$HOME/sim/ardupilot_gazebo/worlds
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export GZ_PARTITION=ecps_pp
rm -f /dev/shm/ecps295_pp_rgb
setsid gz sim -s -r --headless-rendering -v2 ~/sim/person/worlds/$W.sdf > gz_$OUT.log 2>&1 &
GZ=$!
sleep 12
setsid /usr/bin/python3 $G/cam_bridge.py --stream /ecps295/camera:/dev/shm/ecps295_pp_rgb:640x480:rgb > bridge_$OUT.log 2>&1 &
BR=$!
sleep 6
rm -rf $OUT
/usr/bin/python3 $G/person_static.py --world $W --shm /dev/shm/ecps295_pp_rgb --out $OUT --bearings="$B" > static_$OUT.log 2>&1
kill -TERM -- -$BR -$GZ 2>/dev/null; sleep 2; kill -KILL -- -$BR -$GZ 2>/dev/null
rm -f /dev/shm/ecps295_pp_rgb
source ~/miniconda3/etc/profile.d/conda.sh; conda activate flydrones
python $G/person_static_eval.py $OUT > eval_$OUT.txt 2>&1
echo done >> static_$OUT.log

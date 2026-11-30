# x5 campaign (2026-11-24): common environment of every Gazebo batch. Current flight configuration:
# sim-clock pacing, 27 deg cone ToF, flow navigation, route B height, companion failsafe, fast terrain (tf10), position hold.
E=$HOME/sim/wt/x5/ecps295
source ~/miniconda3/etc/profile.d/conda.sh; conda activate flydrones
export ECPS_TOF_CONE3D=1 ECPS_SIMCLOCK=1 NAV=flow ECPS_QUIET_OFF=1
export ECPS_HOLD=pos ECPS_HOLD_YAW_DPS=30 ECPS_HOLD_BRAKE_MPS=0.1
BASE_PARM=$E/sitl/variants/G_extnav_height.parm,$E/sitl/variants/companion_fs.parm,$E/sitl/variants/H_terrain_fast.parm
export EXTRA_PARM=$BASE_PARM

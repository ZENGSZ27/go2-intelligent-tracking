#!/usr/bin/env bash
set -e
source "$HOME/go2_p2/vm_env.sh" build
source "$HOME/.local/share/go2w-vmware-field/underlay/local_setup.bash"
source "$HOME/go2_p2_ws/install/local_setup.bash"
export PYTHONPATH="$HOME/go2_follow_venv/lib/python3.10/site-packages:$HOME/go2_follow_deps/unitree_sdk2_python:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
unset FASTRTPS_DEFAULT_PROFILES_FILE
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="ens33"/></Interfaces></General></Domain></CycloneDDS>'
export YOLO_AUTOINSTALL=false
cd "$HOME/go2_real_follow"
exec python3 real_follow.py --interface ens33 --allow-motion "$@"

#!/usr/bin/env bash
export GO2_TRACKING_BUILD_BASE="$HOME/go2_p2_ws/build"
export GO2_TRACKING_INSTALL_BASE="$HOME/go2_p2_ws/install"
export GO2_TRACKING_VENV="$HOME/go2_p2_venv"
export GO2_TRACKING_ASSETS="$HOME/go2_tracking_assets"
export GALLIUM_DRIVER=llvmpipe
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=2
export GO2_SIM_DOMAIN_ID="${GO2_P2_DOMAIN_ID:-103}"
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/go2_p2/go2_bringup/config/fastdds_sim.xml"
source "$HOME/go2_p2/scripts/env.sh" "${1:-sim}"
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$HOME/.local/lib/python3.10/site-packages"
export ROS_DOMAIN_ID="${GO2_P2_DOMAIN_ID:-103}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11499

export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${XAUTHORITY:-}" ]]; then
    for auth_file in /run/user/$(id -u)/.mutter-Xwaylandauth.*; do
        if [[ -f "$auth_file" ]]; then export XAUTHORITY="$auth_file"; break; fi
    done
fi
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"

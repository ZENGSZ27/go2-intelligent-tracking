#!/usr/bin/env bash
# Shared ROS 2 Humble + CUDA + Python venv environment configuration for go2_intelligent_tracking.
# Must be sourced inside WSL2 Ubuntu-22.04:
#   source /path/to/go2_intelligent_tracking/scripts/env.sh [sim|real|build]

_go2_env_fail() {
    echo "[ERROR] $*" >&2
    return 1 2>/dev/null || exit 1
}

if [[ -r /etc/os-release ]] && [[ "$(. /etc/os-release && echo "${VERSION_ID:-}")" != "22.04" ]]; then
    _go2_env_fail "env.sh must be sourced inside WSL2 Ubuntu-22.04 (ROS 2 Humble)."
fi

_GO2_ENV_MODE="${1:-sim}"
case "$_GO2_ENV_MODE" in
    sim|runtime)
        _GO2_ENV_MODE="sim"
        ;;
    real|build)
        ;;
    *)
        _go2_env_fail "Unsupported env.sh mode '$_GO2_ENV_MODE'. Expected: sim | real | build"
        ;;
esac

_GO2_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GO2_TRACKING_WS_DIR="$(cd "$_GO2_SCRIPT_DIR/.." && pwd)"
export GO2_TRACKING_BUILD_BASE="${GO2_TRACKING_BUILD_BASE:-$HOME/go2_tracking_ws_build/build}"
export GO2_TRACKING_INSTALL_BASE="${GO2_TRACKING_INSTALL_BASE:-$HOME/go2_tracking_ws_build/install}"
export GO2_TRACKING_VENV="${GO2_TRACKING_VENV:-$HOME/go2_tracking_venv}"
export GO2_TRACKING_ASSETS="${GO2_TRACKING_ASSETS:-$HOME/go2_tracking_assets}"
export UNITREE_ROS2_INSTALL="${UNITREE_ROS2_INSTALL:-$HOME/unitree_go2w_ws/unitree_ros2/cyclonedds_ws/install}"
export GO2W_GAZEBO_INSTALL="${GO2W_GAZEBO_INSTALL:-$HOME/unitree_go2w_ws/go2w_gazebo_ws/install}"

# Block ~/.local/lib/python3.10/site-packages (numpy 2.2.6 / opencv 5.1.0) which breaks cv_bridge.
export PYTHONNOUSERSITE=1

_go2_prepend_path_var() {
    local var_name="$1"
    local entry="$2"
    local current="${!var_name:-}"
    if [[ -z "$entry" || ! -e "$entry" ]]; then
        return 0
    fi
    if [[ ":$current:" != *":$entry:"* ]]; then
        export "$var_name=$entry${current:+:$current}"
    fi
}

# ROS 2 setup scripts may reference unset variables such as AMENT_TRACE_SETUP_FILES.
_GO2_HAD_NOUNSET=0
if [[ $- == *u* ]]; then
    _GO2_HAD_NOUNSET=1
fi
set +u

if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [[ -f "$UNITREE_ROS2_INSTALL/local_setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$UNITREE_ROS2_INSTALL/local_setup.bash"
fi
if [[ -f "$GO2W_GAZEBO_INSTALL/local_setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$GO2W_GAZEBO_INSTALL/local_setup.bash"
fi
# NOTE: Never source ~/unitree_go2w_ws/go2w_driver_ws/install; its legacy go2_interfaces shadows ours.

_GO2_VENV_SITE="$GO2_TRACKING_VENV/lib/python3.10/site-packages"
if [[ -d "$GO2_TRACKING_VENV/bin" ]]; then
    export VIRTUAL_ENV="$GO2_TRACKING_VENV"
    _go2_prepend_path_var PATH "$GO2_TRACKING_VENV/bin"
fi
if [[ -d "$_GO2_VENV_SITE" ]]; then
    _go2_prepend_path_var PYTHONPATH "$_GO2_VENV_SITE"
fi

if [[ "$_GO2_ENV_MODE" != "build" && -f "$GO2_TRACKING_INSTALL_BASE/local_setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$GO2_TRACKING_INSTALL_BASE/local_setup.bash"
fi

if [[ "$_GO2_HAD_NOUNSET" -eq 1 ]]; then
    set -u
fi

# WSL2 CUDA driver, Unitree SDK2, and PyTorch/cuDNN runtime libraries for ONNX Runtime & Torch.
_go2_prepend_path_var LD_LIBRARY_PATH "/opt/unitree_robotics/lib"
_go2_prepend_path_var LD_LIBRARY_PATH "/usr/lib/wsl/lib"
if [[ -d "$_GO2_VENV_SITE/torch/lib" ]]; then
    _go2_prepend_path_var LD_LIBRARY_PATH "$_GO2_VENV_SITE/torch/lib"
fi
if [[ -d "$_GO2_VENV_SITE/nvidia" ]]; then
    while IFS= read -r _nvidia_lib_dir; do
        _go2_prepend_path_var LD_LIBRARY_PATH "$_nvidia_lib_dir"
    done < <(find "$_GO2_VENV_SITE/nvidia" -maxdepth 2 -type d -name lib 2>/dev/null | sort)
fi

# Gazebo & WSLg graphics defaults
export GAZEBO_MODEL_DATABASE_URI=""
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"

_go2_prepend_path_var GAZEBO_PLUGIN_PATH "/opt/ros/humble/lib"
_go2_prepend_path_var GAZEBO_PLUGIN_PATH "$GO2_TRACKING_INSTALL_BASE/go2_simulation/lib"
_go2_prepend_path_var GAZEBO_MODEL_PATH "$GO2_TRACKING_INSTALL_BASE/go2_description/share"
_go2_prepend_path_var GAZEBO_MODEL_PATH "$GO2_TRACKING_INSTALL_BASE/go2_simulation/share"

# Middleware & Domain Configuration
if [[ "$_GO2_ENV_MODE" == "real" ]]; then
    if [[ "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" == "$GO2_TRACKING_WS_DIR/go2_bringup/config/fastdds_sim.xml" ]]; then
        unset FASTRTPS_DEFAULT_PROFILES_FILE
    fi
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_LOCALHOST_ONLY=0
    export ROS_DOMAIN_ID="${GO2_REAL_DOMAIN_ID:-0}"
    _GO2_REAL_IFACE="${GO2_REAL_IFACE:-$(ip -o -4 addr show up 2>/dev/null | awk '$4 ~ /^192\.168\.123\./ {print $2; exit}')}"
    if [[ -n "$_GO2_REAL_IFACE" ]]; then
        export GO2_REAL_IFACE="$_GO2_REAL_IFACE"
        export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$_GO2_REAL_IFACE\" priority=\"default\" multicast=\"default\"/></Interfaces><MaxMessageSize>65500B</MaxMessageSize></General><Internal><SocketReceiveBufferSize min=\"4MB\"/></Internal></Domain></CycloneDDS>"
    else
        echo "[WARN] No active 192.168.123.x interface detected; CycloneDDS enabled without CYCLONEDDS_URI interface pin." >&2
        unset CYCLONEDDS_URI
    fi
else
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_LOCALHOST_ONLY=1
    export ROS_DOMAIN_ID="${GO2_SIM_DOMAIN_ID:-92}"
    unset CYCLONEDDS_URI
    if [[ "$_GO2_ENV_MODE" == "sim" && -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]]; then
        # A 720p RGB image exceeds Fast DDS's default SHM segment. This profile
        # stays local, preserves caller overrides, and is never selected in real mode.
        export FASTRTPS_DEFAULT_PROFILES_FILE="$GO2_TRACKING_WS_DIR/go2_bringup/config/fastdds_sim.xml"
    fi
fi

unset _GO2_ENV_MODE _GO2_SCRIPT_DIR _GO2_HAD_NOUNSET _GO2_VENV_SITE _nvidia_lib_dir _GO2_REAL_IFACE
unset -f _go2_prepend_path_var _go2_env_fail

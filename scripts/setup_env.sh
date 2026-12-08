#!/usr/bin/env bash
# Idempotent Python/CUDA/ROS2 environment setup for go2_intelligent_tracking inside WSL2 Ubuntu-22.04.
set -euo pipefail

if [[ -r /etc/os-release ]] && [[ "$(. /etc/os-release && echo "${VERSION_ID:-}")" != "22.04" ]]; then
    if [[ -t 0 ]]; then
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@"
    else
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@" </dev/null
    fi
fi

export PYTHONNOUSERSITE=1
export PIP_USER=0

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
VENV_DIR="${GO2_TRACKING_VENV:-$HOME/go2_tracking_venv}"
ASSETS_DIR="${GO2_TRACKING_ASSETS:-$HOME/go2_tracking_assets}"
BUILD_BASE="${GO2_TRACKING_BUILD_BASE:-$HOME/go2_tracking_ws_build/build}"
INSTALL_BASE="${GO2_TRACKING_INSTALL_BASE:-$HOME/go2_tracking_ws_build/install}"

SKIP_APT=0
SKIP_ASSETS=0
UPGRADE_PIP_PKGS=0
for arg in "$@"; do
    case "$arg" in
        --skip-apt) SKIP_APT=1 ;;
        --skip-assets) SKIP_ASSETS=1 ;;
        --upgrade) UPGRADE_PIP_PKGS=1 ;;
        -h|--help)
            echo "Usage: $0 [--skip-apt] [--skip-assets] [--upgrade]"
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

mkdir -p "$ASSETS_DIR" "$BUILD_BASE" "$INSTALL_BASE"

# 1. Ensure optional ROS 2 Humble apt packages (ros-humble-vision-msgs, python3-venv).
if [[ "$SKIP_APT" -eq 0 ]]; then
    MISSING_APT=()
    for deb in python3-venv python3.10-venv ros-humble-vision-msgs; do
        if ! dpkg-query -W -f='${Status}' "$deb" 2>/dev/null | grep -q "install ok installed"; then
            MISSING_APT+=("$deb")
        fi
    done
    if [[ "${#MISSING_APT[@]}" -gt 0 ]]; then
        echo "[setup_env] Installing apt packages: ${MISSING_APT[*]}"
        if sudo -n true 2>/dev/null; then
            sudo DEBIAN_FRONTEND=noninteractive apt-get update -qq
            sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_APT[@]}"
        else
            echo "[WARN] sudo requires a password; skipping apt install for: ${MISSING_APT[*]}" >&2
        fi
    else
        echo "[OK] Required apt packages already installed."
    fi
fi

# 2. Idempotently create ~/go2_tracking_venv with --system-site-packages.
if [[ ! -x "$VENV_DIR/bin/python" ]]; then
    echo "[setup_env] Creating venv at $VENV_DIR (--system-site-packages)"
    python3 -s -m venv --system-site-packages "$VENV_DIR"
elif ! grep -q "include-system-site-packages = true" "$VENV_DIR/pyvenv.cfg" 2>/dev/null; then
    echo "[setup_env] Recreating $VENV_DIR to enforce include-system-site-packages = true"
    rm -rf "$VENV_DIR"
    python3 -s -m venv --system-site-packages "$VENV_DIR"
else
    echo "[OK] Existing venv found at $VENV_DIR"
fi

VENV_PY="$VENV_DIR/bin/python"

# 3. Install pinned Python/CUDA/AI/Web dependencies using strict constraints (numpy<2, opencv<4.11).
CONSTRAINTS_FILE="$(mktemp)"
trap 'rm -f "$CONSTRAINTS_FILE"' EXIT
cat >"$CONSTRAINTS_FILE" <<'EOF'
numpy==1.26.4
opencv-python==4.10.0.84
opencv-contrib-python==4.10.0.84
protobuf>=4.25.3,<5
EOF

PIP_FLAGS=(-s -m pip install)
if [[ "$UPGRADE_PIP_PKGS" -eq 1 ]]; then
    PIP_FLAGS+=(--upgrade)
fi

"$VENV_PY" -s -m pip install --upgrade pip

# PyTorch CUDA 12.1 + torchvision
if [[ "$UPGRADE_PIP_PKGS" -eq 1 ]] || ! "$VENV_PY" -s -c "import torch, torchvision; assert torch.version.cuda and '12.1' in torch.version.cuda" >/dev/null 2>&1; then
    echo "[setup_env] Installing torch==2.5.1+cu121 & torchvision==0.20.1+cu121..."
    "$VENV_PY" "${PIP_FLAGS[@]}" \
        --extra-index-url https://download.pytorch.org/whl/cu121 \
        -c "$CONSTRAINTS_FILE" \
        "numpy==1.26.4" \
        "torch==2.5.1+cu121" \
        "torchvision==0.20.1+cu121"
else
    echo "[OK] PyTorch cu121 already installed."
fi

# Core vision, ONNX Runtime GPU (1.23.2 for CUDA 12 + Python 3.10), MediaPipe (0.10.21 for mp.solutions + numpy<2), tracking, web, testing
echo "[setup_env] Installing/verifying CV, tracking, ONNX Runtime GPU, MediaPipe, and FastAPI stack..."
"$VENV_PY" "${PIP_FLAGS[@]}" \
    -c "$CONSTRAINTS_FILE" \
    "numpy==1.26.4" \
    "opencv-python==4.10.0.84" \
    "opencv-contrib-python==4.10.0.84" \
    "ultralytics" \
    "onnxruntime-gpu[cuda,cudnn]==1.23.2" \
    "onnx" \
    "mediapipe==0.10.21" \
    "filterpy" \
    "lap" \
    "scipy" \
    "fastapi" \
    "uvicorn[standard]" \
    "websockets" \
    "pydantic" \
    "httpx" \
    "pytest" \
    "pyyaml"

# Re-ensure numpy==1.26.4 & opencv-python==4.10.0.84 remain intact and run pip check
"$VENV_PY" -s -m pip check || {
    echo "[WARN] pip check reported dependency warnings; inspect output above." >&2
}

# 4. Source ROS 2 + venv environment and verify critical imports + cv_bridge.
# shellcheck disable=SC1091
source "$SCRIPT_DIR/env.sh" build

"$VENV_PY" -s - <<'PYEOF'
import sys
import numpy as np
import cv2
import torch
import torchvision
import ultralytics
import onnxruntime as ort
import mediapipe as mp
import filterpy
import lap
import scipy
import fastapi
import uvicorn
import websockets
import pydantic
import pytest
import yaml
import rclpy
from cv_bridge import CvBridge

assert np.__version__.startswith("1.26."), f"Expected numpy 1.26.x, got {np.__version__}"
assert cv2.__version__.startswith("4.10."), f"Expected cv2 4.10.x, got {cv2.__version__}"
assert torch.cuda.is_available(), "CUDA is not available in PyTorch!"
assert hasattr(mp, "solutions") and hasattr(mp.solutions, "hands"), "mediapipe.solutions.hands missing!"

bridge = CvBridge()
sample = np.zeros((120, 160, 3), dtype=np.uint8)
sample[:, :, 1] = 200
msg = bridge.cv2_to_imgmsg(sample, encoding="bgr8")
decoded = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
assert decoded.shape == sample.shape and np.array_equal(decoded, sample), "CvBridge roundtrip mismatch!"

providers = ort.get_available_providers()
print(f"[OK] Python={sys.version.split()[0]} numpy={np.__version__} cv2={cv2.__version__}")
print(f"[OK] torch={torch.__version__} cuda={torch.cuda.is_available()} gpu={torch.cuda.get_device_name(0)}")
print(f"[OK] ultralytics={ultralytics.__version__} ort={ort.__version__} providers={providers}")
print(f"[OK] mediapipe={mp.__version__} scipy={scipy.__version__} fastapi={fastapi.__version__} pytest={pytest.__version__}")
print("[OK] rclpy + CvBridge roundtrip verified.")
PYEOF

# 5. Idempotently download yolov8n.pt and export yolov8n.onnx into ~/go2_tracking_assets/.
if [[ "$SKIP_ASSETS" -eq 0 ]]; then
    PT_PATH="$ASSETS_DIR/yolov8n.pt"
    ONNX_PATH="$ASSETS_DIR/yolov8n.onnx"

    if [[ ! -s "$PT_PATH" ]]; then
        echo "[setup_env] Downloading yolov8n.pt into $PT_PATH..."
        (
            cd "$ASSETS_DIR"
            "$VENV_PY" -s -c "from ultralytics import YOLO; YOLO('yolov8n.pt')"
        )
    else
        echo "[OK] Found existing $PT_PATH"
    fi

    if [[ ! -s "$ONNX_PATH" ]]; then
        echo "[setup_env] Exporting $PT_PATH -> $ONNX_PATH..."
        (
            cd "$ASSETS_DIR"
            "$VENV_PY" -s -c "from ultralytics import YOLO; m = YOLO('$PT_PATH'); m.export(format='onnx', imgsz=640, half=False, simplify=False)"
        ) || echo "[WARN] yolov8n.onnx export failed; yolov8n.pt remains usable." >&2
    else
        echo "[OK] Found existing $ONNX_PATH"
    fi
fi

echo "[SUCCESS] go2_tracking environment setup complete."
echo "  VENV:   $VENV_DIR"
echo "  ASSETS: $ASSETS_DIR"

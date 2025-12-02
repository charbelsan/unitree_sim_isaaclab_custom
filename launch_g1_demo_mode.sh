#!/usr/bin/env bash
# Demo mode launch script - Optimized for 30+ minute stable GUI demos
# Uses lightweight scene and optimized render settings for client demonstrations

set -e

TASK_NAME=${1:-"Isaac-Move-Cylinder-G129-Dex1-Wholebody-Demo"}
ACTION_SOURCE=${2:-"trajectory"}

echo "========================================================"
echo "Isaac Lab Demo Mode - Optimized for Client Presentations"
echo "========================================================"
echo "Task: $TASK_NAME"
echo "Action Source: $ACTION_SOURCE"
echo ""
echo "Optimizations:"
echo "  - Lightweight scene (no heavy warehouse props)"
echo "  - Balanced render settings for quality + stability"
echo "  - Standard kit with proven settings"
echo "  - Target: 30+ minutes continuous operation"
echo "========================================================"
echo ""

# Activate conda environment
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Fix libgcc_s.so.1 version issue
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Run with optimized settings for demo mode
cd /home/ubuntu/unitree_sim_isaaclab
python sim_main.py \
    --task "$TASK_NAME" \
    --device cpu \
    --enable_cameras \
    --action_source "$ACTION_SOURCE" \
    --experience ~/IsaacLab/apps/isaaclab.python.kit \
    --render_interval 8 \
    --camera_write_interval 10 \
    --camera_include "front_camera" \
    2>&1 | tee /tmp/demo_mode.log

#!/bin/bash
# Launch G1 Tasks with Ultra-Light GUI Configuration
# Minimal GPU load for testing and development
# Uses custom ultra-light experience file with aggressive optimizations

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries to fix sensor library loading
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Ultra-light configuration:
# - 640x480 resolution (reduced from 1280x720)
# - Render every 5 steps (reduced frame rate)
# - Single front camera only
# - Camera write every 10 steps
# - No JPEG compression (reduces CPU overhead)
# - All expensive rendering features disabled

echo "================================================"
echo "Isaac Lab Ultra-Light GUI Mode"
echo "================================================"
echo "Resolution: 640x480"
echo "Render interval: Every 5 physics steps"
echo "Camera: Front camera only"
echo "Camera write interval: Every 10 steps"
echo ""
echo "This mode prioritizes stability over visual quality."
echo "Use for testing and debugging only."
echo "================================================"

# Default to Move-Cylinder task if not specified
TASK="${1:-Isaac-Move-Cylinder-G129-Dex1-Wholebody}"

python sim_main.py \
    --task "$TASK" \
    --device cpu \
    --enable_cameras \
    --action_source trajectory \
    --experience ~/IsaacLab/apps/isaaclab.python.ultralight.kit \
    --render_interval 5 \
    --camera_write_interval 10 \
    --camera_include "front_camera" \
    --camera_jpeg_quality 50 \
    "${@:2}"
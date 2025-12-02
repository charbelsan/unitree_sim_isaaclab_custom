#!/bin/bash
# Launch G1 Tasks with Balanced GUI Configuration for Demos
# Optimized for visual quality while maintaining stability
# Uses nodlss kit with additional runtime optimizations

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries to fix sensor library loading
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Balanced configuration:
# - 1280x720 resolution (standard HD)
# - Render every 2-3 steps (smooth enough for demos)
# - Front and wrist cameras enabled
# - Camera write every 5 steps
# - JPEG compression enabled with good quality

echo "================================================"
echo "Isaac Lab Demo GUI Mode"
echo "================================================"
echo "Resolution: 1280x720"
echo "Render interval: Every 2 physics steps"
echo "Cameras: Front and wrist cameras"
echo "Camera write interval: Every 5 steps"
echo ""
echo "This mode balances visual quality and performance."
echo "Suitable for demonstrations and recordings."
echo "================================================"

# Default to Move-Cylinder task if not specified
TASK="${1:-Isaac-Move-Cylinder-G129-Dex1-Wholebody}"

python sim_main.py \
    --task "$TASK" \
    --device cpu \
    --enable_cameras \
    --action_source trajectory \
    --experience ~/IsaacLab/apps/isaaclab.python.nodlss.kit \
    --render_interval 2 \
    --camera_write_interval 5 \
    --camera_include "front_camera,left_wrist_camera,right_wrist_camera" \
    --camera_jpeg \
    --camera_jpeg_quality 85 \
    "${@:2}"
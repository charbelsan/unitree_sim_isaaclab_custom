#!/bin/bash
# Headless mode - recommended for reliable operation without GUI rendering issues
cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries to fix sensor library loading
# LD_PRELOAD ensures system libgcc_s.so.1 (GCC_12.0.0) loads before conda's (GCC_7.0.0)
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Run in headless mode - no GUI rendering, watch via camera streams if needed
python sim_main.py --task Isaac-Move-Cylinder-G129-Dex1-Wholebody \
    --device cpu \
    --headless \
    --enable_cameras \
    --action_source trajectory \
    "$@"

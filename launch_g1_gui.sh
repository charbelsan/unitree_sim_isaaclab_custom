#!/bin/bash
# Launch G1 Move-Cylinder Task with GUI
# Fixes GCC library version issue by using system GCC 12
# Uses custom experience file with DLSS disabled and rendering optimizations

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries to fix sensor library loading
# LD_PRELOAD ensures system libgcc_s.so.1 (GCC_12.0.0) loads before conda's (GCC_7.0.0)
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# NOTE: Environment variables don't work - AppLauncher overrides them
# Must use --experience flag with custom .kit file instead

# Use custom experience file with:
# - DLSS completely disabled (prevents GPU command backlog)
# - Expensive rendering features disabled (reflections, translucency, etc.)
# This reduces GPU backlog from 104 frames to ~1 frame
# WARNING: Even 1-frame delay may still trigger "not responding" dialog
# For reliable operation without GUI issues, use launch_g1_headless.sh instead

# Run the simulation
python sim_main.py --task Isaac-Move-Cylinder-G129-Dex1-Wholebody \
    --device cpu \
    --enable_cameras \
    --action_source trajectory \
    --experience ~/IsaacLab/apps/isaaclab.python.nodlss.kit \
    "$@"

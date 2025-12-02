#!/bin/bash
# Launch G1 with Trajectory Playback (robot will actually move!)
# Uses pre-recorded trajectories instead of waiting for DDS commands
# Includes all performance optimizations for responsive GUI

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Use system GCC 12 libraries to fix sensor library loading
export LD_LIBRARY_PATH="/usr/lib/gcc/x86_64-linux-gnu/12:$LD_LIBRARY_PATH"

# Performance optimizations to prevent GPU command backlog and "not responding" dialog
export OMNI_KIT_AF_DISABLE=1                    # Disable async frame rendering
export OMNI_KIT_RTX_RESOLUTION=1280x720         # Lower resolution for better performance
export OMNI_KIT_DLSS_ENABLE=0                   # Disable DLSS to avoid resize warnings
export CARB_RTX_OVERRIDE_RENDERMODE=performance # Use performance render mode

# Run with trajectory action source to see robot motion
# Default task: Pick-Place (use --task to override)
TASK="${1:-Isaac-PickPlace-RedBlock-G129-Dex1-Joint}"
python sim_main.py --task "$TASK" --device cpu --enable_cameras --action_source trajectory

#!/bin/bash
#
# Launch Isaac Lab G1 Wholebody ROS2 Environment
# This script sources ROS2 environment first, then activates conda
# to provide both ROS2 and Isaac Lab dependencies
#

set -e

echo "=========================================="
echo "Isaac Lab G1 ROS2 Environment Launcher"
echo "=========================================="

# Setup Isaac Sim's bundled ROS2 environment
echo "🔧 Setting up Isaac Sim bundled ROS2 (Humble)..."
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/opt/IsaacSim-5.1/exts/isaacsim.ros2.bridge/humble/lib

echo "✅ Isaac Sim ROS2 environment configured"
echo "   ROS_DISTRO: $ROS_DISTRO"
echo "   RMW_IMPLEMENTATION: $RMW_IMPLEMENTATION"

# Check if conda is available
if ! command -v conda &> /dev/null; then
    echo "❌ Error: conda not found in PATH"
    echo "   Please install conda or check your installation"
    exit 1
fi

# Activate isaaclab_5x conda environment
echo "🔧 Activating isaaclab_5x conda environment..."
source ~/miniconda3/bin/activate isaaclab_5x

if [ "$CONDA_DEFAULT_ENV" != "isaaclab_5x" ]; then
    echo "❌ Error: Failed to activate isaaclab_5x environment"
    echo "   Current environment: $CONDA_DEFAULT_ENV"
    exit 1
fi

echo "✅ Conda environment activated: $CONDA_DEFAULT_ENV"

# Navigate to unitree_sim_isaaclab directory
cd "$(dirname "$0")/../.."
echo "📁 Working directory: $(pwd)"

# Run the Isaac Lab script
echo "🚀 Launching G1 with Isaac Sim bundled ROS2..."
echo ""
python examples/isaac_sim_demos/g1_ros_wholebody_v3.py "$@"

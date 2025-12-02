#!/bin/bash
# Launch G1 Tasks with Performance Monitoring
# Includes GPU monitoring and log analysis for debugging

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Function to monitor GPU in background
monitor_gpu() {
    echo "Starting GPU monitor (writing to gpu_monitor.log)..."
    while true; do
        echo "$(date '+%Y-%m-%d %H:%M:%S')" >> gpu_monitor.log
        nvidia-smi --query-gpu=utilization.gpu,utilization.memory,memory.used,memory.free,temperature.gpu --format=csv,noheader >> gpu_monitor.log
        sleep 2
    done
}

# Function to monitor semaphore gaps
monitor_semaphores() {
    LOG_DIR="/home/ubuntu/miniconda3/envs/unitree_sim_env/lib/python3.11/site-packages/omni/logs/Kit/Isaac-Sim/5.0"
    LATEST_LOG=$(ls -t $LOG_DIR/*.log 2>/dev/null | head -1)

    if [ -n "$LATEST_LOG" ]; then
        echo "Monitoring semaphore gaps in: $LATEST_LOG"
        tail -f "$LATEST_LOG" | grep --line-buffered "actualSemaphore" | while read line; do
            echo "[$(date '+%H:%M:%S')] $line"
            # Extract numbers and calculate gap
            actual=$(echo $line | grep -oP 'actualSemaphore: \K\d+')
            expected=$(echo $line | grep -oP 'expectedSemaphore: \K\d+')
            if [ -n "$actual" ] && [ -n "$expected" ]; then
                gap=$((actual - expected))
                if [ $gap -gt 10 ]; then
                    echo "⚠️  WARNING: Large semaphore gap: $gap (actual: $actual, expected: $expected)"
                fi
            fi
        done
    fi
}

# Parse arguments
MONITOR_MODE="basic"
TASK="${1:-Isaac-Move-Cylinder-G129-Dex1-Wholebody}"
KIT_FILE="~/IsaacLab/apps/isaaclab.python.ultralight.kit"
EXTRA_ARGS=()

shift # Remove first argument (task name)
for arg in "$@"; do
    case $arg in
        --monitor=*)
            MONITOR_MODE="${arg#*=}"
            ;;
        --kit=*)
            KIT_FILE="${arg#*=}"
            ;;
        *)
            EXTRA_ARGS+=("$arg")
            ;;
    esac
done

echo "================================================"
echo "Isaac Lab Performance Monitoring Mode"
echo "================================================"
echo "Monitor mode: $MONITOR_MODE"
echo "Task: $TASK"
echo "Kit file: $KIT_FILE"
echo "================================================"

# Start monitoring based on mode
case $MONITOR_MODE in
    full)
        echo "Starting full monitoring (GPU + semaphores)..."
        monitor_gpu &
        GPU_PID=$!
        monitor_semaphores &
        SEM_PID=$!
        ;;
    gpu)
        echo "Starting GPU monitoring only..."
        monitor_gpu &
        GPU_PID=$!
        ;;
    semaphore)
        echo "Starting semaphore monitoring only..."
        monitor_semaphores &
        SEM_PID=$!
        ;;
    *)
        echo "Basic mode - no background monitoring"
        ;;
esac

# Launch simulation
python sim_main.py \
    --task "$TASK" \
    --device cpu \
    --enable_cameras \
    --action_source trajectory \
    --experience "$KIT_FILE" \
    --render_interval 5 \
    --camera_write_interval 10 \
    --camera_include "front_camera" \
    --enable_profiling \
    --profile_interval 100 \
    "${EXTRA_ARGS[@]}"

# Cleanup monitoring processes
if [ -n "$GPU_PID" ]; then
    kill $GPU_PID 2>/dev/null
    echo "GPU monitoring stopped. Results in gpu_monitor.log"
fi
if [ -n "$SEM_PID" ]; then
    kill $SEM_PID 2>/dev/null
fi

echo "================================================"
echo "Simulation ended. Check gpu_monitor.log for GPU usage history."
echo "================================================"
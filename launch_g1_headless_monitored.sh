#!/bin/bash
# Launch G1 Tasks in Headless Mode with Full Monitoring
# Ultra-light configuration for maximum stability and performance tracking

cd /home/ubuntu/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# Force system GCC 12 libraries
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD"

# Parse arguments
TASK="${1:-Isaac-Move-Cylinder-G129-Dex1-Wholebody}"
DURATION="${2:-180}"  # Default 3 minutes
MONITOR_GPU="${3:-true}"

LOG_DIR="./headless_test_logs"
mkdir -p "$LOG_DIR"
TIMESTAMP=$(date '+%Y%m%d_%H%M%S')
TEST_LOG="$LOG_DIR/test_${TIMESTAMP}.log"

echo "================================================"
echo "Isaac Lab Headless Monitored Mode"
echo "================================================"
echo "Task: $TASK"
echo "Test duration: $DURATION seconds"
echo "Monitor GPU: $MONITOR_GPU"
echo "Log file: $TEST_LOG"
echo "================================================"
echo ""

# Function to monitor GPU
monitor_gpu() {
    local log_file="$LOG_DIR/gpu_${TIMESTAMP}.csv"
    echo "Timestamp,GPU_Util%,MEM_Util%,MEM_Used_MB,MEM_Free_MB,Temp_C" > "$log_file"

    while true; do
        nvidia-smi --query-gpu=utilization.gpu,utilization.memory,memory.used,memory.free,temperature.gpu --format=csv,noheader,nounits | \
        awk -v ts="$(date '+%Y-%m-%d %H:%M:%S')" '{print ts","$0}' >> "$log_file"
        sleep 2
    done
}

# Function to monitor semaphores
monitor_semaphores() {
    local log_file="$LOG_DIR/semaphore_${TIMESTAMP}.log"
    LOG_DIR_ISAAC="/home/ubuntu/miniconda3/envs/unitree_sim_env/lib/python3.11/site-packages/omni/logs/Kit/Isaac-Sim/5.0"

    # Wait for log file to be created
    sleep 5

    LATEST_LOG=$(ls -t "$LOG_DIR_ISAAC"/*.log 2>/dev/null | head -1)

    if [ -n "$LATEST_LOG" ]; then
        echo "Monitoring: $LATEST_LOG" > "$log_file"
        tail -f "$LATEST_LOG" | grep --line-buffered "actualSemaphore" | while read line; do
            timestamp=$(date '+%H:%M:%S')
            echo "[$timestamp] $line" | tee -a "$log_file"

            # Extract and check gap
            actual=$(echo "$line" | grep -oP 'actualSemaphore: \K\d+')
            expected=$(echo "$line" | grep -oP 'expectedSemaphore: \K\d+')
            if [ -n "$actual" ] && [ -n "$expected" ]; then
                gap=$((actual - expected))
                if [ $gap -gt 10 ]; then
                    echo "⚠️  WARNING: Large semaphore gap: $gap" | tee -a "$log_file"
                fi
            fi
        done
    fi
}

# Start monitoring based on settings
if [ "$MONITOR_GPU" = "true" ]; then
    echo "Starting GPU monitor..."
    monitor_gpu &
    GPU_PID=$!
    echo "GPU monitoring PID: $GPU_PID"
fi

echo "Starting semaphore monitor..."
monitor_semaphores &
SEM_PID=$!
echo "Semaphore monitoring PID: $SEM_PID"

# Record start time
START_TIME=$(date +%s)
echo "Test started at: $(date)" | tee "$TEST_LOG"
echo "" | tee -a "$TEST_LOG"

# Launch simulation in headless mode with monitoring
echo "Launching simulation..." | tee -a "$TEST_LOG"
timeout $DURATION python sim_main.py \
    --task "$TASK" \
    --device cpu \
    --headless \
    --enable_cameras \
    --action_source trajectory \
    --experience ~/IsaacLab/apps/isaaclab.python.ultralight.kit \
    --render_interval 2 \
    --camera_write_interval 5 \
    --camera_include "front_camera" \
    --camera_jpeg \
    --camera_jpeg_quality 75 \
    --enable_profiling \
    --profile_interval 100 \
    --stats_interval 30 \
    2>&1 | tee -a "$TEST_LOG"

EXIT_CODE=$?
END_TIME=$(date +%s)
ELAPSED=$((END_TIME - START_TIME))

echo "" | tee -a "$TEST_LOG"
echo "================================================" | tee -a "$TEST_LOG"
echo "Test completed at: $(date)" | tee -a "$TEST_LOG"
echo "Elapsed time: $ELAPSED seconds" | tee -a "$TEST_LOG"
echo "Exit code: $EXIT_CODE" | tee -a "$TEST_LOG"

# Kill monitoring processes
if [ -n "$GPU_PID" ]; then
    kill $GPU_PID 2>/dev/null
    echo "GPU monitoring stopped"
fi
if [ -n "$SEM_PID" ]; then
    kill $SEM_PID 2>/dev/null
    echo "Semaphore monitoring stopped"
fi

# Generate summary
echo "" | tee -a "$TEST_LOG"
echo "================================================" | tee -a "$TEST_LOG"
echo "Performance Summary" | tee -a "$TEST_LOG"
echo "================================================" | tee -a "$TEST_LOG"

if [ "$MONITOR_GPU" = "true" ] && [ -f "$LOG_DIR/gpu_${TIMESTAMP}.csv" ]; then
    echo "" | tee -a "$TEST_LOG"
    echo "GPU Statistics:" | tee -a "$TEST_LOG"
    tail -n +2 "$LOG_DIR/gpu_${TIMESTAMP}.csv" | awk -F',' '
    BEGIN {
        max_gpu=0; sum_gpu=0; count=0;
        max_mem=0; sum_mem=0;
        max_temp=0;
    }
    {
        count++;
        gpu=$2; mem=$3; temp=$6;
        if (gpu>max_gpu) max_gpu=gpu;
        sum_gpu+=gpu;
        if (mem>max_mem) max_mem=mem;
        sum_mem+=mem;
        if (temp>max_temp) max_temp=temp;
    }
    END {
        print "  Average GPU Util: " sum_gpu/count "%";
        print "  Max GPU Util: " max_gpu "%";
        print "  Average Memory Used: " sum_mem/count " MB";
        print "  Max Memory Used: " max_mem " MB";
        print "  Max Temperature: " max_temp " C";
    }
    ' | tee -a "$TEST_LOG"
fi

if [ -f "$LOG_DIR/semaphore_${TIMESTAMP}.log" ]; then
    SEM_COUNT=$(grep -c "actualSemaphore" "$LOG_DIR/semaphore_${TIMESTAMP}.log" 2>/dev/null || echo "0")
    WARN_COUNT=$(grep -c "WARNING: Large semaphore gap" "$LOG_DIR/semaphore_${TIMESTAMP}.log" 2>/dev/null || echo "0")
    echo "" | tee -a "$TEST_LOG"
    echo "Semaphore Statistics:" | tee -a "$TEST_LOG"
    echo "  Total semaphore events: $SEM_COUNT" | tee -a "$TEST_LOG"
    echo "  Large gap warnings: $WARN_COUNT" | tee -a "$TEST_LOG"
fi

echo "" | tee -a "$TEST_LOG"
echo "All logs saved to: $LOG_DIR" | tee -a "$TEST_LOG"
echo "================================================" | tee -a "$TEST_LOG"

exit $EXIT_CODE
# Unitree G1 Isaac Sim Setup and Usage Guide

## Overview
This guide covers the complete setup, configuration, and usage of the Unitree G1 humanoid robot simulation using Isaac Sim 5.0 and Isaac Lab v2.2.0.

## Table of Contents
1. [Environment Setup](#environment-setup)
2. [Critical Fixes Applied](#critical-fixes-applied)
3. [Running Simulations](#running-simulations)
4. [Available Tasks](#available-tasks)
5. [Troubleshooting](#troubleshooting)

---

## Environment Setup

### 1. Prerequisites
- Ubuntu 22.04
- NVIDIA GPU with driver 550.144.03 or compatible
- Miniconda/Anaconda
- GCC 12 (required for sensor libraries)

### 2. Conda Environment
```bash
# Environment name: unitree_sim_env
conda activate unitree_sim_env

# Key packages:
# - Python 3.11
# - Isaac Sim 5.0.0
# - Isaac Lab v2.2.0
# - PyTorch (CPU version for this setup)
```

### 3. Critical Environment Variable
**IMPORTANT**: To fix GCC library version issues with Isaac Sim sensor libraries:

```bash
export LD_LIBRARY_PATH="/usr/lib/gcc/x86_64-linux-gnu/12:$LD_LIBRARY_PATH"
```

This must be set **before** running any Isaac Sim simulation to avoid black screen issues in GUI mode.

### 4. GCC 12 Installation
If not already installed:
```bash
sudo apt-get update
sudo apt-get install -y gcc-12 g++-12 libstdc++6
```

---

## Critical Fixes Applied

### Fix 1: Missing USD Assets
**Problem**: FileNotFoundError for robot and scene USD files.

**Solution**: Asset files were copied from `unitree_sim_isaaclab_usds/` to expected locations:

```bash
# Table asset
cp unitree_sim_isaaclab_usds/assets/objects/table_with_yellowbox.usd \
   assets/objects/table_with_yellowbox.usd

# G1 robot assets
cp -r unitree_sim_isaaclab_usds/assets/robots/g1-29dof-dex1-base-fix-usd/* \
   assets/robots/g1-29dof-dex1-base-fix-usd/
```

### Fix 2: Isaac Lab AttributeErrors
**Problem**: Multiple AttributeError exceptions during cleanup when environment fails to initialize.

**Files Patched**:

#### `/home/ubuntu/IsaacLab/source/isaaclab/isaaclab/envs/manager_based_rl_env.py` (lines 312-319)
```python
def close(self):
    if not self._is_closed:
        # destructor is order-sensitive
        if hasattr(self, 'command_manager'):
            del self.command_manager
        if hasattr(self, 'reward_manager'):
            del self.reward_manager
        if hasattr(self, 'termination_manager'):
            del self.termination_manager
        if hasattr(self, 'curriculum_manager'):
            del self.curriculum_manager
        # call the parent class to close the environment
        super().close()
```

#### `/home/ubuntu/IsaacLab/source/isaaclab/isaaclab/envs/manager_based_env.py` (lines 458-469, 483)
```python
# In close() method:
if hasattr(self, 'viewport_camera_controller'):
    del self.viewport_camera_controller
if hasattr(self, 'action_manager'):
    del self.action_manager
# ... similar for observation_manager, event_manager, recorder_manager, scene

# Line 483:
if hasattr(self, '_window') and self._window is not None:
    self._window = None
```

#### `/home/ubuntu/IsaacLab/source/isaaclab/isaaclab/assets/asset_base.py` (lines 351-359)
```python
def _clear_callbacks(self) -> None:
    """Clears the callbacks."""
    if hasattr(self, '_prim_deletion_callback_id') and self._prim_deletion_callback_id:
        SimulationManager.deregister_callback(self._prim_deletion_callback_id)
        self._prim_deletion_callback_id = None
    # ... similar for _initialize_handle, _invalidate_initialize_handle
```

#### `/home/ubuntu/IsaacLab/source/isaaclab/isaaclab/sensors/camera/camera.py` (line 166)
```python
def __del__(self):
    """Unsubscribes from callbacks and detach from the replicator registry."""
    super().__del__()
    # delete from replicator registry
    if hasattr(self, '_rep_registry') and hasattr(self, '_render_product_paths'):
        for _, annotators in self._rep_registry.items():
            # ...
```

### Fix 3: Debug Logging
Enhanced error reporting in `sim_main.py`:
```python
# Lines 180-183 and 309-312
print(f"[DEBUG] Creating gym environment with task: {args_cli.task}")
env = gym.make(args_cli.task, cfg=env_cfg).unwrapped
print(f"[DEBUG] Environment created successfully")

except Exception as e:
    print(f"\nFailed to create environment: {e}")
    import traceback
    traceback.print_exc()
    return
```

---

## Running Simulations

### Option 1: Using Launch Script (Recommended)
```bash
cd ~/unitree_sim_isaaclab
./launch_g1_gui.sh
```

This script automatically:
- Activates the correct conda environment
- Sets the required LD_LIBRARY_PATH
- Launches the simulation with GUI

### Option 2: Manual Execution
```bash
cd ~/unitree_sim_isaaclab
source ~/miniconda3/etc/profile.d/conda.sh
conda activate unitree_sim_env

# CRITICAL: Set library path first
export LD_LIBRARY_PATH="/usr/lib/gcc/x86_64-linux-gnu/12:$LD_LIBRARY_PATH"

# Run simulation
python sim_main.py --task Isaac-PickPlace-RedBlock-G129-Dex1-Joint \
                   --device cpu \
                   --enable_cameras
```

### Option 3: Headless Mode (No GUI)
```bash
python sim_main.py --task Isaac-PickPlace-RedBlock-G129-Dex1-Joint \
                   --device cpu \
                   --enable_cameras \
                   --headless
```

### Option 4: Livestream Mode (Remote Viewing)
```bash
python sim_main.py --task Isaac-PickPlace-RedBlock-G129-Dex1-Joint \
                   --device cpu \
                   --enable_cameras \
                   --livestream 1
```
Access via browser at: `http://<server-ip>:49100`

---

## Available Tasks

### G1 29DOF with Dex1 Hands (Joint Control)
```bash
--task Isaac-PickPlace-RedBlock-G129-Dex1-Joint
```
- Control mode: Joint position control
- DOF: 29 body joints + Dex1 hand actuators
- Scene: Warehouse with table and red block
- Cameras: 4 cameras (world, front, left wrist, right wrist)

### G1 29DOF with Dex1 Hands (Wholebody Control)
```bash
--task Isaac-Move-Cylinder-G129-Dex1-Wholebody
```
- Control mode: Wholebody coordinated control
- Scene: Cylinder manipulation task

### Additional Task Options
Check available tasks:
```bash
python sim_main.py --help
# Or look in: tasks/g1_tasks/
```

---

## Command-Line Arguments

### Essential Arguments
- `--task`: Task name (required)
- `--device`: Computing device (`cpu` or `cuda`)
- `--enable_cameras`: Enable camera rendering
- `--headless`: Run without GUI
- `--livestream {0,1,2}`: Enable livestreaming

### Action Source Options
- `--action_source dds`: Use DDS communication (default)
- `--action_source trajectory`: Playback pre-recorded trajectory
- `--action_source policy`: Use trained policy
- `--action_source file`: Load actions from file

### Performance Options
- `--step_hz`: Simulation step frequency
- `--render_interval`: Rendering interval
- `--physics_dt`: Physics timestep
- `--solver_iterations`: PhysX solver iterations

### Example with Multiple Options
```bash
python sim_main.py \
    --task Isaac-PickPlace-RedBlock-G129-Dex1-Joint \
    --device cpu \
    --enable_cameras \
    --action_source dds \
    --step_hz 50 \
    --camera_jpeg \
    --camera_jpeg_quality 85
```

---

## Troubleshooting

### Black Screen in GUI Mode
**Symptom**: Isaac Sim window opens but shows only black screen.

**Solution**: Ensure GCC 12 libraries are in LD_LIBRARY_PATH:
```bash
export LD_LIBRARY_PATH="/usr/lib/gcc/x86_64-linux-gnu/12:$LD_LIBRARY_PATH"
```

Or use the launch script which sets this automatically.

### AttributeError During Startup
**Symptom**: `AttributeError: 'ManagerBasedRLEnv' object has no attribute 'command_manager'`

**Cause**: Environment failed during initialization; cleanup code tried to delete non-existent attributes.

**Solution**: These errors should be fixed by the patches listed above. Check that all Isaac Lab patches are applied.

### FileNotFoundError for USD Files
**Symptom**: `FileNotFoundError: USD file not found at path at: '...'`

**Solution**:
1. Check that assets were copied from `unitree_sim_isaaclab_usds/` to `assets/`
2. Verify PROJECT_ROOT environment variable is set correctly
3. See "Fix 1: Missing USD Assets" section above

### GCC Version Error
**Symptom**:
```
Error: /home/ubuntu/miniconda3/envs/unitree_sim_env/bin/../lib/libgcc_s.so.1:
version `GCC_12.0.0' not found
```

**Solution**:
1. Install GCC 12: `sudo apt-get install gcc-12 g++-12`
2. Set LD_LIBRARY_PATH as shown above
3. Use the launch script

### Simulation Runs But Robot Doesn't Move
**Symptom**: Environment loads successfully but robot stays in default pose.

**Possible Causes**:
1. No action source providing commands
2. DDS not connected
3. Action source misconfigured

**Solutions**:
- Check `--action_source` argument
- For DDS: Verify DDS topics are publishing
- Use `--action_source trajectory` for playback testing

### Camera Images Not Saving
**Symptom**: Cameras initialize but images aren't written to disk.

**Solution**:
- Check `--enable_cameras` flag is set
- Verify `--camera_jpeg` option if JPEG output needed
- Check write permissions in output directory

### GUI "Not Responding" or Freezing (IMPORTANT!)
**Symptom**: Isaac Sim GUI shows "Application Not Responding" dialog or appears frozen, even though the stage is loaded and the process is running.

**Cause**: GPU command backlog due to render queue being backed up. This happens when:
- DLSS is resizing small render products
- Multiple Replicator RGB streams are active
- Async frame rendering creates command list conflicts

**Solution**: The updated `launch_g1_gui.sh` script includes performance optimizations that prevent this issue:
```bash
export OMNI_KIT_AF_DISABLE=1                    # Disable async frame rendering
export OMNI_KIT_RTX_RESOLUTION=1280x720         # Lower resolution
export OMNI_KIT_DLSS_ENABLE=0                   # Disable DLSS
export CARB_RTX_OVERRIDE_RENDERMODE=performance # Performance mode
```

**IMPORTANT**: Always use `launch_g1_gui.sh` instead of running `python sim_main.py` directly!

**Note**: You may also see non-fatal MDL warnings (`OmniUe4Base_1.mdl not found`) - these can be safely ignored as materials will fall back to defaults.

### Robot Loaded But Not Moving
**Symptom**: The simulation runs, GUI is responsive, G1 robot is visible in the scene, but the robot doesn't move.

**Cause**: By default, sim_main.py uses `--action_source dds`, which means it's waiting for external DDS commands. Without a DDS controller connected, the robot will just stand in its default pose while physics runs.

**Solutions**:

1. **Quick Demo - Use Trajectory Playback** (Shows immediate robot motion):
```bash
./launch_g1_trajectory.sh
# Or for a specific task:
./launch_g1_trajectory.sh Isaac-Move-Cylinder-G129-Dex1-Wholebody
```

2. **Manual Control - Connect DDS Controller**:
```python
from dds.dds_master import DDSManager
dds = DDSManager()
# Send commands to /robot/g129/command topic
```

3. **Policy-Based Control**:
```bash
python sim_main.py --task <task> --action_source policy --device cpu
```

**Action Source Options**:
- `dds` (default): Waits for external DDS commands - robot won't move without controller
- `trajectory`: Plays back pre-recorded movements - robot moves immediately
- `policy`: Uses trained RL policy if available
- `file`: Loads actions from file

---

## Environment Structure

```
/home/ubuntu/unitree_sim_isaaclab/
├── sim_main.py                 # Main simulation entry point
├── launch_g1_gui.sh           # Launch script with GCC fix & performance optimizations
├── launch_g1_trajectory.sh    # Launch with trajectory playback (robot moves!)
├── assets/                     # USD asset files (copied here)
│   ├── objects/
│   │   ├── table_with_yellowbox.usd
│   │   └── small_warehouse_digital_twin/
│   └── robots/
│       └── g1-29dof-dex1-base-fix-usd/
├── tasks/                      # Task configurations
│   ├── g1_tasks/              # G1-specific tasks
│   └── common_scene/          # Shared scene configs
├── dds/                        # DDS communication
├── robots/                     # Robot configuration
└── utils/                      # Utilities

/home/ubuntu/IsaacLab/          # Isaac Lab installation
└── source/isaaclab/isaaclab/
    └── envs/                   # Patched environment files
```

---

## DDS Communication

The simulation supports DDS (Data Distribution Service) for real-time robot control:

### DDS Topics
- `/robot/g129/state`: Robot state (joint positions, velocities)
- `/robot/g129/command`: Joint commands
- `/robot/dex1/state`: Dex1 hand state
- `/robot/sim_state`: Simulation state

### Connecting External Controller
```python
# Example: Publishing commands via DDS
from dds.dds_master import DDSManager

dds = DDSManager()
# Send joint commands...
```

---

## Performance Tips

1. **Use CPU device for debugging**: `--device cpu` is more stable for development
2. **Reduce rendering load**: Lower `--render_interval` or use `--headless`
3. **JPEG compression**: Use `--camera_jpeg --camera_jpeg_quality 75` for faster camera output
4. **Solver iterations**: Decrease `--solver_iterations` if physics accuracy isn't critical

---

## Summary

This setup has been tested and verified to work with:
- ✅ Isaac Sim 5.0.0
- ✅ Isaac Lab v2.2.0
- ✅ Ubuntu 22.04
- ✅ NVIDIA L40S GPU
- ✅ AWS DCV for remote GUI access
- ✅ Multiple G1 tasks (pick-place, wholebody control)

All critical errors (AttributeErrors, FileNotFoundErrors, GCC version issues) have been resolved with the fixes documented above.

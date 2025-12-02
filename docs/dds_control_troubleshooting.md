# DDS Run Command Troubleshooting (Unitree G1 / Isaac Lab)

This note documents what we changed to make `rt/run_command/cmd` reliably reach
the sim, and the steps to verify/fix DDS command delivery when the robot does
not move.

## Symptoms
- Robot does not respond to `send_commands_keyboard.py` or MCP `unitree_run_command`.
- Sim logs show `run_command` subscriber initialized, but no commands received.
- DDS interface errors like “failed to enumerate interfaces for udp”.

## Root Causes Found
- CycloneDDS interface binding failed (no loopback specified; netlink permissions).
- DDS subscriber existing but messages not making it into the control loop.
- Shared memory names not consistent when created from different processes.
- Image server port (5555) conflicts prevented ZMQ vision, blocking “see while act”.

## Fixes Implemented
1) **Direct DDS subscriber + bridge in the action provider**
   - `action_provider/action_provider_wh_dds.py` now:
     - Subscribes directly to `rt/run_command/cmd` (domain 1) and caches latest command.
     - Reads a shared-memory bridge `isaac_run_command_bridge` before DDS SHM.
     - Falls back to legacy run_command shared memory.

2) **Keyboard sender writes to bridge**
   - `send_commands_keyboard.py` publishes to DDS *and* writes every command to
     `/dev/shm/isaac_run_command_bridge` so the sim can consume it even if DDS fails.

3) **Stable shared-memory creation**
   - `dds/sharedmemorymanager.py` now honors explicit names (no random `psm_*` when
     a name is provided), ensuring bridge/shm are shared across processes.

4) **MCP tool publishes to DDS + bridge**
   - `/home/ubuntu/ros-mcp-server/scripts/unitree/publish_run_command.py` writes the
     same command to the bridge (attach if present; create as last resort) and
     publishes over DDS with loopback DDS config.

5) **Loopback DDS config and LD_PRELOAD**
   - Use CycloneDDS loopback to avoid interface discovery failures:
     `export CYCLONEDDS_URI='<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress></General></Domain></CycloneDDS>'`
   - Keep sensor libs happy: `export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD`

6) **Image server port conflicts**
   - If port 5555 is busy, start sim with `--disable_image_server` (no ZMQ vision).
   - Otherwise ensure old sims are killed so ZMQ vision (seeing while acting) works.

## How to Run (known-good sequence)
```bash
conda activate unitree_sim_env
export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libgcc_s.so.1:$LD_PRELOAD
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress></General></Domain></CycloneDDS>'

# Start sim (Wholebody, Dex1, DDS control)
python sim_main.py --device cuda:0 --enable_cameras \
  --task Isaac-Move-Cylinder-G129-Dex1-Wholebody \
  --enable_wholebody_dds --enable_dex1_dds \
  --action_source dds_wholebody --robot_type g129 --stats_interval 10

# In another shell, keyboard control
python send_commands_keyboard.py
```
Expected in sim log when commands arrive:
`[run_command_use] bridge -> [vx, vy, yaw, height]` or direct cache lines.

## Verification Checklist
- `/dev/shm/isaac_run_command_bridge` exists while sim is running.
- Sim log shows `[run_command_direct] subscriber initialized...` and
  `[run_command_bridge] shared memory bridge initialized`.
- Sending a command (keyboard or MCP) produces `[run_command_use] bridge -> ...` in sim log.
- If using vision: ZMQ port 5555 is free and `unitree_grab_image` succeeds.

## If Robot Still Doesn’t Move
1) Ensure sim action_source is `dds_wholebody` (not `dds`).
2) Verify bridge exists: `ls /dev/shm | grep isaac_run_command_bridge`.
3) Re-send a command via MCP tool: `unitree_run_command([0.6,0,0,0.85])` and watch sim log.
4) If no bridge logs, kill stale sims on 5555 and relaunch.
5) If DDS errors persist, run both sim and sender with `sudo -E` (netlink perms).

## Notes
- The bridge is 512 bytes; payload is JSON `{"run_command": [vx, vy, yaw, height]}`.
- Direct DDS subscriber uses domain 1.
- Keyboard and MCP tools now share the same bridge name for reliability.


#!/usr/bin/env python3
"""
Isaac Sim G1 with Hardcoded Isaac Lab Standing Pose + ROS2

This version hardcodes the standing pose from Isaac Lab to avoid import issues.
Configuration from: G129_CFG_WITH_DEX1_WHOLEBODY in robots/unitree.py
"""

from isaacsim import SimulationApp
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

simulation_app = SimulationApp({"headless": args.headless})

# Now import other modules (including Isaac Lab config)
import numpy as np
import omni.graph.core as og
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
import os
import sys

# Add Isaac Lab to path to import robot configs
sys.path.insert(0, os.path.join(os.environ.get("PROJECT_ROOT", "/home/ubuntu/unitree_sim_isaaclab")))

# Import Isaac Lab G1 config (safe after SimulationApp creation)
from robots.unitree import G129_CFG_WITH_DEX1_WHOLEBODY

print("="*60)
print("Isaac Sim G1 with Isaac Lab Config + ROS2")
print("="*60)

# Extract values from Isaac Lab config
PROJECT_ROOT = os.environ.get("PROJECT_ROOT", "/home/ubuntu/unitree_sim_isaaclab")

# Get USD path from config
# Isaac Lab config has format: f"{project_root}/assets/robots/..." where project_root is a variable
# We need to reconstruct the actual path
# The config file shows: usd_path=f"{project_root}/assets/robots/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd"
# Actual location: {PROJECT_ROOT}/unitree_sim_isaaclab_usds/assets/robots/...
G1_USD_PATH = f"{PROJECT_ROOT}/unitree_sim_isaaclab_usds/assets/robots/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd"

# Get initial height from config
G1_INITIAL_HEIGHT = G129_CFG_WITH_DEX1_WHOLEBODY.init_state.pos[2]  # z-coordinate = 0.80

# Get joint positions from Isaac Lab config (regex patterns)
config_joint_pos = G129_CFG_WITH_DEX1_WHOLEBODY.init_state.joint_pos

print(f"🤖 G1 Configuration (from Isaac Lab):")
print(f"   - Source: robots.unitree.G129_CFG_WITH_DEX1_WHOLEBODY")
print(f"   - USD: {G1_USD_PATH}")
print(f"   - Initial height: {G1_INITIAL_HEIGHT}m")
print(f"   - Knee joint config: {config_joint_pos['.*_knee_joint']:.2f} rad")
print(f"   - Hip pitch config: {config_joint_pos['.*_hip_pitch_joint']:.2f} rad")
print("="*60)

# Create world
my_world = World(stage_units_in_meters=1.0)

# Load warehouse
warehouse_path = "/Isaac/Environments/Simple_Warehouse/warehouse.usd"
add_reference_to_stage(usd_path=warehouse_path, prim_path="/World/warehouse")
print("✅ Warehouse loaded")

# Add G1
g1_prim_path = "/World/G1"
add_reference_to_stage(usd_path=G1_USD_PATH, prim_path=g1_prim_path)

g1_robot = Robot(
    prim_path=g1_prim_path,
    name="g1_robot",
    position=np.array([0.0, 0.0, G1_INITIAL_HEIGHT])
)
my_world.scene.add(g1_robot)
print(f"✅ G1 added at height {G1_INITIAL_HEIGHT}m")

# Reset world
my_world.reset()
g1_robot.initialize()

# Apply standing pose
print("⚙️  Applying Isaac Lab standing pose...")
articulation_controller = g1_robot.get_articulation_controller()

# G1 has 33 joints in this order (from USD):
# Legs (12): left_hip_yaw, left_hip_roll, left_hip_pitch, left_knee, left_ankle_pitch, left_ankle_roll,
#            right_hip_yaw, right_hip_roll, right_hip_pitch, right_knee, right_ankle_pitch, right_ankle_roll
# Waist (3): waist_yaw, waist_roll, waist_pitch
# Arms (14): left_shoulder_pitch, left_shoulder_roll, left_shoulder_yaw, left_elbow, left_wrist_roll, left_wrist_pitch, left_wrist_yaw,
#            right_shoulder_pitch, right_shoulder_roll, right_shoulder_yaw, right_elbow, right_wrist_roll, right_wrist_pitch, right_wrist_yaw
# Hands (4): left_hand_Joint1_1, left_hand_Joint2_1, right_hand_Joint1_1, right_hand_Joint2_1

# Build standing pose from Isaac Lab config values
# Isaac Lab uses regex patterns (.*_joint_name), we expand them to ordered array
standing_pose_33dof = np.array([
    # Left leg: yaw, roll, pitch, knee, ankle_pitch, ankle_roll
    0.0,  # hip_yaw (not in config, defaults to 0)
    0.0,  # hip_roll (not in config, defaults to 0)
    config_joint_pos[".*_hip_pitch_joint"],      # -0.20
    config_joint_pos[".*_knee_joint"],            # 0.42
    config_joint_pos[".*_ankle_pitch_joint"],     # -0.23
    0.0,  # ankle_roll (not in config, defaults to 0)

    # Right leg: yaw, roll, pitch, knee, ankle_pitch, ankle_roll
    0.0,  # hip_yaw
    0.0,  # hip_roll
    config_joint_pos[".*_hip_pitch_joint"],      # -0.20
    config_joint_pos[".*_knee_joint"],            # 0.42
    config_joint_pos[".*_ankle_pitch_joint"],     # -0.23
    0.0,  # ankle_roll

    # Waist: yaw, roll, pitch (not in config, all default to 0)
    0.0, 0.0, 0.0,

    # Left arm: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll, wrist_pitch, wrist_yaw
    config_joint_pos["left_shoulder_pitch_joint"],   # 0.35
    config_joint_pos["left_shoulder_roll_joint"],     # 0.18
    0.0,  # shoulder_yaw (not in config, defaults to 0)
    config_joint_pos[".*_elbow_joint"],               # 0.87
    0.0, 0.0, 0.0,  # wrist joints (not in config, default to 0)

    # Right arm: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll, wrist_pitch, wrist_yaw
    config_joint_pos["right_shoulder_pitch_joint"],  # 0.35
    config_joint_pos["right_shoulder_roll_joint"],    # -0.18
    0.0,  # shoulder_yaw
    config_joint_pos[".*_elbow_joint"],               # 0.87
    0.0, 0.0, 0.0,  # wrist joints

    # Hands: left1, left2, right1, right2
    config_joint_pos["left_hand_Joint1_1"],          # 0.024
    config_joint_pos["left_hand_Joint2_1"],          # 0.024
    config_joint_pos["right_hand_Joint1_1"],         # 0.024
    config_joint_pos["right_hand_Joint2_1"],         # 0.024
])

initial_action = ArticulationAction(joint_positions=standing_pose_33dof)
articulation_controller.apply_action(initial_action)

# Settle
for _ in range(20):
    my_world.step(render=True)

print("✅ Standing pose applied (33 joints)")
print(f"   Knee bend: {standing_pose_33dof[3]:.2f} rad")

# Enable ROS2 bridge extension
print("🔧 Loading ROS2 bridge extension...")
import omni.kit.app
from omni.isaac.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")

# Wait for extension to load
for _ in range(10):
    my_world.step(render=True)

print("✅ ROS2 bridge extension loaded")

# Setup ROS2 - using EXACT pattern from working ros2_controlled_g1_camera.py
print("\n🔧 Setting up ROS2 OmniGraph...")
joint_control_graph = og.Controller.edit(
    {
        "graph_path": "/G1_JointControl",
        "evaluator_name": "execution",
        "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION,
    },
    {
        og.Controller.Keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("ROS2Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
            ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
        ],
        og.Controller.Keys.CONNECT: [
            ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
            ("ROS2Context.outputs:context", "PublishJointState.inputs:context"),
            ("ROS2Context.outputs:context", "SubscribeJointState.inputs:context"),
            ("SubscribeJointState.outputs:execOut", "ArticulationController.inputs:execIn"),
            ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
            ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
            ("SubscribeJointState.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
        ],
        og.Controller.Keys.SET_VALUES: [
            ("PublishJointState.inputs:targetPrim", g1_prim_path),
            ("PublishJointState.inputs:topicName", "/joint_states"),
            ("PublishJointState.inputs:queueSize", 10),
            ("SubscribeJointState.inputs:topicName", "/isaac_joint_commands"),
            ("SubscribeJointState.inputs:queueSize", 10),
            ("ArticulationController.inputs:robotPath", g1_prim_path),
        ],
    },
)
print("✅ ROS2 configured: /joint_states, /isaac_joint_commands")

print("\n🚀 Simulation running...")
print("   G1 should be standing with proper pose!")
print("="*60)

step_count = 0
try:
    while simulation_app.is_running():
        my_world.step(render=True)
        step_count += 1

        if step_count % 2000 == 0:
            print(f"✓ Step {step_count}")

except KeyboardInterrupt:
    print("\n⏹️  Stopped")

simulation_app.close()

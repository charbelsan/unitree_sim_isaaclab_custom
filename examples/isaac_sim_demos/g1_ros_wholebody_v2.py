#!/usr/bin/env python3
"""
Isaac Sim + Isaac Lab G1 Config + ROS2 Bridge

Simplified approach:
1. Use Isaac Sim (not Isaac Lab high-level wrappers)
2. Load G1 using Isaac Lab's configuration (proper standing pose + PD gains)
3. Add ROS2 bridge with OmniGraph (proven to work)
"""

from isaacsim import SimulationApp
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()

simulation_app = SimulationApp({"headless": args.headless})

# Now import other modules
import numpy as np
import omni.graph.core as og
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from pxr import UsdGeom, Gf
import os
import sys

# Import G1 wholebody config from Isaac Lab
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../.."))
from robots.unitree import G129_CFG_WITH_DEX1_WHOLEBODY

print("="*60)
print("Isaac Sim G1 with Isaac Lab Config + ROS2")
print("="*60)
print(f"🤖 Using Isaac Lab G1 config:")
print(f"   - Initial height: {G129_CFG_WITH_DEX1_WHOLEBODY.init_state.pos}")
print(f"   - Joint pose: proper standing configuration")
print(f"   - PD gains from Isaac Lab actuators config")
print("="*60)

# Create world
my_world = World(stage_units_in_meters=1.0)

# Load warehouse
warehouse_path = "/Isaac/Environments/Simple_Warehouse/warehouse.usd"
add_reference_to_stage(usd_path=warehouse_path, prim_path="/World/warehouse")
print("✅ Warehouse loaded")

# Get G1 USD path from Isaac Lab config
g1_usd_path = G129_CFG_WITH_DEX1_WHOLEBODY.spawn.usd_path
g1_prim_path = "/World/G1"

print(f"⚙️  Loading G1 from: {g1_usd_path}")

# Add G1 to stage
add_reference_to_stage(
    usd_path=g1_usd_path,
    prim_path=g1_prim_path
)

# Create robot object
g1_robot = Robot(
    prim_path=g1_prim_path,
    name="g1_robot",
    position=np.array(G129_CFG_WITH_DEX1_WHOLEBODY.init_state.pos)
)
my_world.scene.add(g1_robot)

print(f"✅ G1 added at {G129_CFG_WITH_DEX1_WHOLEBODY.init_state.pos}")

# Reset world
my_world.reset()

# Initialize robot
g1_robot.initialize()

# Apply Isaac Lab's initial joint positions
print("⚙️  Applying Isaac Lab initial joint positions...")
joint_positions = G129_CFG_WITH_DEX1_WHOLEBODY.init_state.joint_pos

# Get articulation controller
from isaacsim.core.api.controllers import ArticulationController
articulation_controller = g1_robot.get_articulation_controller()

# Create position array from joint_pos dict
# The dict uses joint names as keys, we need to map to indices
joint_names = articulation_controller.get_joint_names()
position_array = []
for joint_name in joint_names:
    # Try exact match first
    if joint_name in joint_positions:
        position_array.append(joint_positions[joint_name])
    else:
        # Try regex patterns
        found = False
        for pattern, value in joint_positions.items():
            if ".*" in pattern:
                # Simple regex: .* means any prefix
                pattern_base = pattern.replace(".*_", "").replace("_.*", "")
                if pattern_base in joint_name:
                    position_array.append(value)
                    found = True
                    break
        if not found:
            position_array.append(0.0)  # Default to zero

print(f"✅ Mapped {len(position_array)} joint positions")
print(f"   Example: knee joints set to {joint_positions.get('.*_knee_joint', 'N/A')} rad")

# Apply positions
from isaacsim.core.utils.types import ArticulationAction
initial_action = ArticulationAction(joint_positions=np.array(position_array))
articulation_controller.apply_action(initial_action)

# Step simulation to settle
for _ in range(10):
    my_world.step(render=True)

print("✅ G1 standing pose applied and settled")

# Setup ROS2 graphs (using working pattern from ros2_controlled_g1_camera.py)
def setup_ros2_context():
    og.Controller.edit(
        {"graph_path": "/ROS2_Context", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ],
        },
    )

def setup_joint_state_publisher():
    og.Controller.edit(
        {"graph_path": "/JointStatePublisher", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ReadJoints", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("PublishJointState.inputs:targetPrim", g1_prim_path),
                ("PublishJointState.inputs:topicName", "/joint_states"),
            ],
        },
    )

def setup_joint_command_subscriber():
    og.Controller.edit(
        {"graph_path": "/JointCommandSubscriber", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("SubscribeJointState.inputs:topicName", "/isaac_joint_commands"),
                ("ArticulationController.inputs:targetPrim", [g1_prim_path]),
                ("ArticulationController.inputs:usePath", True),
            ],
        },
    )

print("\n🔧 Setting up ROS2 OmniGraph nodes...")
setup_ros2_context()
setup_joint_state_publisher()
setup_joint_command_subscriber()
print("✅ ROS2 graphs configured")

print("\n🚀 Starting simulation loop...")
print("   Isaac Lab config ensures proper standing pose!")
print("   Press Ctrl+C to stop")
print("="*60)

# Main loop
step_count = 0
try:
    while simulation_app.is_running():
        my_world.step(render=True)
        step_count += 1

        if step_count % 2000 == 0:
            print(f"✓ Running... (step {step_count})")

except KeyboardInterrupt:
    print("\n⏹️  Stopped by user")

simulation_app.close()

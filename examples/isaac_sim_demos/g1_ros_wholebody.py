#!/usr/bin/env python3
"""
Isaac Lab G1 Wholebody Environment with ROS2 Bridge

Uses Isaac Lab's proper G1 configuration (standing pose + PD gains) with ROS2 integration.
This solves the standing pose problem by using Isaac Lab's init_state configuration system.

Publishes:
- /joint_states: Robot joint positions/velocities
- /rgb: Camera RGB image
- /depth: Camera depth image
- /imu/data: IMU sensor data

Subscribes:
- /isaac_joint_commands: Joint position commands from policy
"""

from isaacsim import SimulationApp
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true", help="Run in headless mode")
args = parser.parse_args()

# Create SimulationApp first (before other imports)
simulation_app = SimulationApp({"headless": args.headless})

# Now import Isaac Lab and Isaac Sim modules
import numpy as np
import omni.graph.core as og
from isaaclab.sim import SimulationContext
from isaaclab.assets import Articulation
from isaaclab.sensors import Camera, CameraCfg, Imu, ImuCfg
from isaaclab.sim.utils import bind_physics_material, bind_visual_material
from pxr import UsdGeom, Gf, UsdPhysics, PhysxSchema
import omni.isaac.core.utils.stage as stage_utils
from omni.isaac.core.utils.prims import create_prim

# Import G1 wholebody configuration from robots
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../.."))
from robots.unitree import G129_CFG_WITH_DEX1_WHOLEBODY

print("=" * 60)
print("Isaac Lab G1 Wholebody ROS2 Environment")
print("=" * 60)
print("🤖 Using G129_CFG_WITH_DEX1_WHOLEBODY configuration")
print("   - Standing pose: knees bent at 0.42 rad")
print("   - PD gains: Kp=150-200, Kd=5.0 for legs")
print("📡 ROS2 Topics:")
print("   - Publishing: /joint_states, /rgb, /depth, /imu/data")
print("   - Subscribing: /isaac_joint_commands")
print("=" * 60)

# Create simulation context
sim = SimulationContext(
    physics_dt=1.0 / 200.0,  # 200 Hz physics
    rendering_dt=1.0 / 60.0,  # 60 Hz rendering
    backend="torch",
    device="cuda:0"
)

# Setup scene
stage = stage_utils.get_current_stage()

# Add ground plane
ground_prim = create_prim("/World/ground", "Xform", position=np.array([0.0, 0.0, 0.0]))
ground_geom = UsdGeom.Mesh.Define(stage, "/World/ground/mesh")
ground_geom.CreatePointsAttr([(-50, -50, 0), (50, -50, 0), (50, 50, 0), (-50, 50, 0)])
ground_geom.CreateFaceVertexCountsAttr([4])
ground_geom.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
ground_geom.CreateExtentAttr([(-50, -50, 0), (50, 50, 0)])
ground_geom.CreateDoubleSidedAttr(False)

# Add physics to ground
UsdPhysics.CollisionAPI.Apply(ground_geom.GetPrim())
physx_collision_api = PhysxSchema.PhysxCollisionAPI.Apply(ground_geom.GetPrim())

# Add warehouse (optional visual environment)
warehouse_path = "/Isaac/Environments/Simple_Warehouse/warehouse.usd"
try:
    create_prim(
        "/World/warehouse",
        "Xform",
        position=np.array([0.0, 0.0, 0.0]),
        usd_path=warehouse_path
    )
    print("✅ Warehouse environment loaded")
except:
    print("⚠️  Warehouse not found, continuing with ground plane only")

# Configure G1 with proper standing pose
g1_config = G129_CFG_WITH_DEX1_WHOLEBODY.replace(
    prim_path="/World/G1",
)

# Spawn G1 robot
print(f"⚙️  Spawning G1 from: {g1_config.spawn.usd_path}")
g1_config.spawn.func("/World/G1", g1_config.spawn, translation=g1_config.init_state.pos)

# Create articulation
g1_robot = Articulation(g1_config)

# Add camera to G1 head
camera_cfg = CameraCfg(
    prim_path="/World/G1/torso_link/head_camera",
    update_period=0.033,  # 30 Hz
    height=720,
    width=1280,
    data_types=["rgb", "distance_to_image_plane"],
    spawn=None,  # Camera attached to robot
)
# Position camera in front of head
camera_prim = create_prim(camera_cfg.prim_path, "Camera")
UsdGeom.Xformable(camera_prim).AddTranslateOp().Set(Gf.Vec3d(0.2, 0.0, 0.1))  # Forward, centered, up
camera = Camera(camera_cfg)

# Add IMU sensor to torso
imu_cfg = ImuCfg(
    prim_path="/World/G1/torso_link",
    update_period=0.01,  # 100 Hz
    offset=ImuCfg.OffsetCfg(
        pos=(0.0, 0.0, 0.0),
        rot=(1.0, 0.0, 0.0, 0.0),
    ),
)
imu_sensor = Imu(imu_cfg)

# Reset simulation
sim.reset()
g1_robot.reset()
camera.reset()
imu_sensor.reset()

print(f"✅ G1 spawned at {g1_config.init_state.pos}")
print(f"✅ Initial joint positions set (standing pose)")
print(f"✅ Camera added at /World/G1/torso_link/head_camera")
print(f"✅ IMU sensor added to torso")

# Setup ROS2 graphs
def setup_ros2_context():
    """Create ROS2 context node"""
    keys = og.Controller.Keys
    graph_path = "/ROS2_Context"

    (graph, nodes, _, _) = og.Controller.edit(
        graph_path,
        {
            keys.CREATE_NODES: [
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ],
            keys.SET_VALUES: [
                ("Context.inputs:domain_id", 0),
            ],
        },
    )
    return graph

def setup_joint_state_publisher():
    """Setup ROS2 joint state publisher"""
    keys = og.Controller.Keys
    graph_path = "/JointStatePublisher"

    (graph, nodes, _, _) = og.Controller.edit(
        graph_path,
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ReadJointState", "isaacsim.core.nodes.IsaacArticulationController"),
                ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                ("ReadJointState.outputs:jointNames", "PublishJointState.inputs:jointNames"),
                ("ReadJointState.outputs:positionCommand", "PublishJointState.inputs:positionCommand"),
                ("ReadJointState.outputs:velocityCommand", "PublishJointState.inputs:velocityCommand"),
                ("ReadJointState.outputs:effortCommand", "PublishJointState.inputs:effortCommand"),
                ("Context.outputs:context", "PublishJointState.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("ReadJointState.inputs:robotPath", "/World/G1"),
                ("PublishJointState.inputs:topicName", "/joint_states"),
            ],
        },
    )

def setup_joint_command_subscriber():
    """Setup ROS2 joint command subscriber"""
    keys = og.Controller.Keys
    graph_path = "/JointCommandSubscriber"

    (graph, nodes, _, _) = og.Controller.edit(
        graph_path,
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ApplyJointState", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ApplyJointState.inputs:execIn"),
                ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                ("SubscribeJointState.outputs:jointNames", "ApplyJointState.inputs:jointNames"),
                ("SubscribeJointState.outputs:positionCommand", "ApplyJointState.inputs:positionCommand"),
                ("SubscribeJointState.outputs:velocityCommand", "ApplyJointState.inputs:velocityCommand"),
                ("SubscribeJointState.outputs:effortCommand", "ApplyJointState.inputs:effortCommand"),
            ],
            keys.SET_VALUES: [
                ("SubscribeJointState.inputs:topicName", "/isaac_joint_commands"),
                ("ApplyJointState.inputs:robotPath", "/World/G1"),
            ],
        },
    )

def setup_camera_publishers():
    """Setup ROS2 camera publishers"""
    keys = og.Controller.Keys
    graph_path = "/CameraPublishers"

    (graph, nodes, _, _) = og.Controller.edit(
        graph_path,
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("CreateRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("GetViewportRGB", "isaacsim.core.nodes.IsaacGetViewportRenderProduct"),
                ("PublishRGB", "isaacsim.ros2.bridge.ROS2PublishImage"),
                ("PublishDepth", "isaacsim.ros2.bridge.ROS2PublishImage"),
                ("PublishCameraInfo", "isaacsim.ros2.bridge.ROS2PublishCameraInfo"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "CreateRenderProduct.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishRGB.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishDepth.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishCameraInfo.inputs:execIn"),
                ("Context.outputs:context", "PublishRGB.inputs:context"),
                ("Context.outputs:context", "PublishDepth.inputs:context"),
                ("Context.outputs:context", "PublishCameraInfo.inputs:context"),
                ("CreateRenderProduct.outputs:renderProductPath", "PublishRGB.inputs:renderProductPath"),
                ("CreateRenderProduct.outputs:renderProductPath", "PublishDepth.inputs:renderProductPath"),
                ("CreateRenderProduct.outputs:renderProductPath", "PublishCameraInfo.inputs:renderProductPath"),
            ],
            keys.SET_VALUES: [
                ("CreateRenderProduct.inputs:cameraPrim", "/World/G1/torso_link/head_camera"),
                ("PublishRGB.inputs:topicName", "/rgb"),
                ("PublishRGB.inputs:type", "rgb"),
                ("PublishDepth.inputs:topicName", "/depth"),
                ("PublishDepth.inputs:type", "depth"),
                ("PublishCameraInfo.inputs:topicName", "/camera_info"),
            ],
        },
    )

def setup_imu_publisher():
    """Setup ROS2 IMU publisher"""
    keys = og.Controller.Keys
    graph_path = "/IMUPublisher"

    (graph, nodes, _, _) = og.Controller.edit(
        graph_path,
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ReadIMU", "isaacsim.sensors.physics.IsaacReadIMU"),
                ("PublishIMU", "isaacsim.ros2.bridge.ROS2PublishImu"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "ReadIMU.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishIMU.inputs:execIn"),
                ("Context.outputs:context", "PublishIMU.inputs:context"),
                ("ReadIMU.outputs:linAcc", "PublishIMU.inputs:linearAcceleration"),
                ("ReadIMU.outputs:angVel", "PublishIMU.inputs:angularVelocity"),
                ("ReadIMU.outputs:orientation", "PublishIMU.inputs:orientation"),
            ],
            keys.SET_VALUES: [
                ("ReadIMU.inputs:imuPrim", "/World/G1/torso_link"),
                ("PublishIMU.inputs:topicName", "/imu/data"),
                ("PublishIMU.inputs:frameId", "imu_link"),
            ],
        },
    )

# Create ROS2 graphs
print("\n🔧 Setting up ROS2 OmniGraph nodes...")
setup_ros2_context()
setup_joint_state_publisher()
setup_joint_command_subscriber()
setup_camera_publishers()
setup_imu_publisher()
print("✅ ROS2 graphs configured")

print("\n🚀 Starting simulation loop...")
print("   Press Ctrl+C to stop")
print("=" * 60)

# Main simulation loop
step_count = 0
try:
    while simulation_app.is_running():
        # Step simulation
        sim.step()

        # Update sensors
        g1_robot.update(dt=sim.get_physics_dt())
        camera.update(dt=sim.get_physics_dt())
        imu_sensor.update(dt=sim.get_physics_dt())

        step_count += 1

        # Print status every 10 seconds
        if step_count % 2000 == 0:
            print(f"✓ Running... (step {step_count}, time {sim.current_time:.1f}s)")

except KeyboardInterrupt:
    print("\n\n⏹️  Simulation stopped by user")

print("=" * 60)
print("Shutting down...")
simulation_app.close()

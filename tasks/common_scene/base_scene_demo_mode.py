# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Demo-optimized scene configuration
Lightweight scene for client demos - maintains visual quality while reducing GPU load
Removes heavy warehouse props, keeps essential elements for impressive manipulation demos
"""
import isaaclab.sim as sim_utils
from isaaclab.assets import  AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import GroundPlaneCfg, UsdFileCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from tasks.common_config import   CameraBaseCfg  # isort: skip
import os

project_root = os.environ.get("PROJECT_ROOT")
custom_room_usd = os.environ.get("UNITREE_CUSTOM_ROOM_USD")

@configclass
class TableCylinderSceneDemoCfg(InteractiveSceneCfg):
    """Demo-optimized scene configuration
    Lightweight environment designed for 30+ minute stable GUI demos
    - No heavy warehouse USD (removed 100+ props)
    - Clean ground plane with simple walls for context
    - Maintains visual quality on robot and manipulation objects
    - Optimized for client demos with MCP control
    """

    # Ground plane - simple, clean floor
    ground = AssetBaseCfg(
        prim_path="/World/ground",
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=[0.0, 0.0, 0.0]
        ),
        spawn=GroundPlaneCfg(
            size=(20.0, 20.0),  # Large enough to feel spacious
            color=(0.25, 0.25, 0.25),  # Professional dark gray
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0,
                dynamic_friction=1.0,
                restitution=0.0
            )
        ),
    )

    # Optional: load an external room USD (e.g. SAGE-3D) for navigation/demo testing.
    # Usage:
    #   export UNITREE_CUSTOM_ROOM_USD=/abs/path/to/room_with_collision.usda
    # Notes:
    # - Keep the default demo props (tables/object) so existing demo tasks still run.
    # - The custom room is spawned under env-specific prim path for consistency.
    if custom_room_usd:
        room_walls = AssetBaseCfg(
            prim_path="/World/envs/env_.*/Room",
            init_state=AssetBaseCfg.InitialStateCfg(
                pos=[0.0, 0.0, 0.0],
                rot=[1.0, 0.0, 0.0, 0.0],
            ),
            spawn=UsdFileCfg(
                usd_path=str(custom_room_usd),
            ),
        )

    # Back wall for visual context
    back_wall = AssetBaseCfg(
        prim_path="/World/envs/env_.*/BackWall",
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=[0.0, -5.0, 1.5],  # Behind the robot
            rot=[1.0, 0.0, 0.0, 0.0]
        ),
        spawn=sim_utils.CuboidCfg(
            size=(10.0, 0.2, 3.0),  # Wide, thin, tall wall
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.8, 0.8, 0.8),  # Light gray
                metallic=0.0,
                roughness=0.5
            ),
        ),
    )

    # Side wall for depth perception
    side_wall = AssetBaseCfg(
        prim_path="/World/envs/env_.*/SideWall",
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=[-5.0, 0.0, 1.5],  # To the left
            rot=[0.707, 0.0, 0.0, 0.707]  # 90 degree rotation
        ),
        spawn=sim_utils.CuboidCfg(
            size=(10.0, 0.2, 3.0),  # Wide, thin, tall wall
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.75, 0.75, 0.75),  # Slightly darker gray
                metallic=0.0,
                roughness=0.5
            ),
        ),
    )

    # Packing table 1 - keep for manipulation task
    packing_table1 = AssetBaseCfg(
        prim_path="/World/envs/env_.*/PackingTable_1",
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=[-2.35644, -3.45572, -0.2],
            rot=[0.70091, 0.0, 0.0, 0.71325]
        ),
        spawn=UsdFileCfg(
            usd_path=f"{project_root}/assets/objects/PackingTable_2/PackingTable.usd",
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
        ),
    )

    # Packing table 2 - keep for workspace context
    packing_table2 = AssetBaseCfg(
        prim_path="/World/envs/env_.*/PackingTable_2",
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=[-3.97225, -4.3424, -0.2],
            rot=[1.0, 0.0, 0.0, 0.0]
        ),
        spawn=UsdFileCfg(
            usd_path=f"{project_root}/assets/objects/PackingTable/PackingTable.usd",
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
        ),
    )

    # Manipulation object - high quality cylinder
    object = RigidObjectCfg(
        prim_path="/World/envs/env_.*/Object",
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=[-2.58514, -2.78975, 0.84],
            rot=[1, 0, 0, 0]
        ),
        spawn=sim_utils.CylinderCfg(
            radius=0.018,
            height=0.35,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.4),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(
                diffuse_color=(0.15, 0.15, 0.15),  # Dark metallic cylinder
                metallic=1.0,
                roughness=0.3  # Shiny for visual appeal
            ),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                friction_combine_mode="max",
                restitution_combine_mode="min",
                static_friction=1.5,
                dynamic_friction=1.5,
                restitution=0.0,
            ),
        ),
    )

    # Optimized lighting - single dome light for clean appearance
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(
            color=(0.9, 0.9, 1.0),  # Slightly cool white for modern look
            intensity=2500.0,  # Reduced from 3000 to lower GPU load
        ),
    )

    # World camera for nice viewing angle
    world_camera = CameraBaseCfg.get_camera_config(
        prim_path="/World/PerspectiveCamera",
        pos_offset=(-1.9, -5.0, 1.8),
        rot_offset=(-0.40614, 0.78544, 0.4277, -0.16986)
    )

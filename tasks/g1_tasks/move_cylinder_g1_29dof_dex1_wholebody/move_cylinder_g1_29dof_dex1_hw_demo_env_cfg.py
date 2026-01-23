# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""
Demo-optimized variant of Move-Cylinder task
Uses lightweight scene for stable 30+ minute GUI demos
Identical task logic, just optimized scene for client demonstrations
"""
import tempfile
import torch
from dataclasses import MISSING

from pink.tasks import FrameTask

import isaaclab.envs.mdp as base_mdp
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import EventTermCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.utils import configclass
from isaaclab.assets import ArticulationCfg
from isaaclab.sensors import ContactSensorCfg
from . import mdp

from tasks.common_config import  G1RobotPresets, CameraPresets
from tasks.common_event.event_manager import SimpleEvent, SimpleEventManager

# USE DEMO-OPTIMIZED SCENE (removes heavy warehouse, keeps visual quality)
from tasks.common_scene.base_scene_demo_mode import TableCylinderSceneDemoCfg
import os

##
# Scene definition
##

_custom_room = os.environ.get("UNITREE_CUSTOM_ROOM_USD")
_robot_init_pos = [0.0, 0.0, 0.8] if _custom_room else [-3.9, -2.81811, 0.8]

@configclass
class ObjectTableSceneCfg(TableCylinderSceneDemoCfg):
    """Demo-optimized scene configuration
    Inherits from TableCylinderSceneDemoCfg which has:
    - No heavy warehouse USD (70-80% GPU load reduction)
    - Simple walls and ground for visual context
    - Same tables and manipulation objects
    - Optimized for 30+ minute stable demos
    """

    # Humanoid robot w/ arms higher
    robot: ArticulationCfg = G1RobotPresets.g1_29dof_dex1_wholebody(
        init_pos=_robot_init_pos,
        init_rot=(1, 0, 0, 0)
    )

    contact_forces = ContactSensorCfg(
        prim_path="/World/envs/env_.*/Robot/.*",
        history_length=10,
        track_air_time=True,
        debug_vis=False
    )

    # Camera configuration - DEMO MODE: Only front camera to reduce GPU load
    front_camera = CameraPresets.g1_front_camera()
    # Wrist and world cameras disabled for demo stability
    # left_wrist_camera = CameraPresets.left_gripper_wrist_camera()
    # right_wrist_camera = CameraPresets.right_gripper_wrist_camera()
    # robot_camera = CameraPresets.g1_world_camera()

##
# MDP settings (identical to regular task)
##

@configclass
class ActionsCfg:
    """Joint position action configuration"""
    joint_pos = mdp.JointPositionActionCfg(
        asset_name="robot",
        joint_names=[".*"],
        scale=1.0,
        use_default_offset=True
    )

@configclass
class ObservationsCfg:
    """Observation configuration"""
    @configclass
    class PolicyCfg(ObsGroup):
        """Policy observation group"""
        robot_joint_state = ObsTerm(func=mdp.get_robot_boy_joint_states)
        robot_gipper_state = ObsTerm(func=mdp.get_robot_gipper_joint_states)
        camera_image = ObsTerm(func=mdp.get_camera_image)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    policy: PolicyCfg = PolicyCfg()

@configclass
class TerminationsCfg:
    pass

@configclass
class RewardsCfg:
    reward = RewTerm(func=mdp.compute_reward, weight=1.0)

@configclass
class EventCfg:
    pass

##
# Environment configuration
##

@configclass
class MoveCylinderG129Dex1WholebodyDemoEnvCfg(ManagerBasedRLEnvCfg):
    """Demo-optimized Move-Cylinder environment configuration

    Key differences from regular config:
    - Uses TableCylinderSceneDemoCfg (lightweight scene)
    - Identical task logic and MDP settings
    - Optimized for 30+ minute GUI stability
    - Perfect for client demos with MCP control
    """

    # Scene settings
    scene: ObjectTableSceneCfg = ObjectTableSceneCfg(num_envs=1, env_spacing=2.5)

    # Basic settings
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    events: EventCfg = EventCfg()

    # MDP settings
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self):
        """Post initialization"""
        self.decimation = 4
        self.episode_length_s = 120.0  # 2 minute episodes
        self.sim.dt = 1 / 200.0  # 200 Hz physics
        self.sim.render_interval = self.decimation
        self.sim.physx.bounce_threshold_velocity = 0.2
        self.sim.physx.gpu_found_lost_aggregate_pairs_capacity = 1024 * 1024 * 4
        self.sim.physx.gpu_total_aggregate_pairs_capacity = 16 * 1024
        self.sim.physx.friction_correlation_distance = 0.00625

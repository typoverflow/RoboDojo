from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
import isaaclab.sim as sim_utils

from env.global_configs import ROBOTS_PATH


def get_robot_config():
    # Joint/link names follow the upstream i2rt yam.urdf that YAM.usd is imported from
    # (chain: base -> link1..link5 -> gripper, fingers on prismatic joint7/joint8).
    # Armature and torque limits come from the tuned abc MuJoCo model
    # (dm4340 for joint1-3: +-28 Nm, dm4310 for joint4-6: +-10 Nm).
    # MuJoCo kp/kv do not carry over to IsaacLab stiffness/damping, so the gains
    # below start from the x5 values scaled by YAM's lower torque limits and are
    # expected to be retuned against a joint-tracking check.
    return ArticulationCfg(
        spawn=sim_utils.UsdFileCfg(
            usd_path=f"{ROBOTS_PATH}/yam/YAM.usd",
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=True,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0,
                fix_root_link=True,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            # "home" keyframe from the tuned abc model; joint7/joint8 at 0 = gripper OPEN.
            joint_pos={
                "joint1": 0.0,
                "joint2": 1.047,
                "joint3": 1.047,
                "joint4": 0.0,
                "joint5": 0.0,
                "joint6": 0.0,
                "joint7": 0.0,
                "joint8": 0.0,
            },
            pos=(0.25, -0.25, 0.0),
            rot=(0.707, 0, 0, 0.707),
        ),
        actuators={
            "arm_proximal": ImplicitActuatorCfg(
                joint_names_expr=["joint[1-3]"],
                effort_limit_sim=28.0,
                velocity_limit_sim=5.0,
                stiffness=1230.0,
                damping=60.0,
                armature=0.032,
            ),
            "arm_distal": ImplicitActuatorCfg(
                joint_names_expr=["joint[4-6]"],
                effort_limit_sim=10.0,
                velocity_limit_sim=5.0,
                stiffness=440.0,
                damping=25.0,
                armature=0.0018,
            ),
            "gripper": ImplicitActuatorCfg(
                joint_names_expr=["joint7", "joint8"],
                effort_limit_sim=100.0,
                stiffness=2300.0,
                damping=100.0,
                armature=0.1,
            ),
        },
    )

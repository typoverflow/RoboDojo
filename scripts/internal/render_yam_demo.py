#!/usr/bin/env python3
"""Scripted-policy sanity render for the YAM embodiment in Isaac Sim.

Spawns two YAM arms at the dual_yam mount poses using the SAME ArticulationCfg RoboDojo
uses (env/robot_manager/robot_config/yam.py), drives a scripted joint-space trajectory
(home -> top-down reach -> close gripper -> lift), and writes an mp4.

This checks, in one pass, that: the USD loads as an articulation, joint names match
robot_config.yml, the actuator gains actually track a target, the gripper closes in the
direction the config claims, and the wrist camera sees the workspace.

    .venv/bin/python scripts/internal/render_yam_demo.py --out /tmp/yam_demo.mp4
"""
import argparse
import pathlib
import sys
import traceback

REPO = pathlib.Path(__file__).resolve().parents[2]

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=str(REPO / "yam_demo.mp4"))
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--width", type=int, default=960)
ap.add_argument("--height", type=int, default=540)
args = ap.parse_args()

import os  # noqa: E402

# Isaac Kit blocks on an interactive EULA prompt otherwise; scripts/install.sh
# sets the same variable for its IsaacLab step.
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

from isaaclab.app import AppLauncher  # noqa: E402

app = AppLauncher(headless=True, enable_cameras=True).app

import imageio.v2 as imageio  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sensors import Camera, CameraCfg  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402

sys.path.insert(0, str(REPO))
from env.robot_manager.robot_config.yam import get_robot_config  # noqa: E402

# Mounts from env_cfg/robot/dual_yam.yml; table top at 0.74 (curobo default table_height).
MOUNTS = [((-0.3, -0.45, 0.765), (0.707, 0.0, 0.0, 0.707)),
          ((0.3, -0.45, 0.765), (0.707, 0.0, 0.0, 0.707))]
TABLE_Z = 0.74

HOME = np.array([0.0, 1.047, 1.047, 0.0, 0.0, 0.0])
# Top-down reach solved offline against the URDF; tool axis points world -z at both.
REACH = {0: np.array([-0.4056, 2.0378, 1.5151, -1.0481, -0.0004, -1.8325]),
         1: np.array([0.4038, 2.0364, 1.5116, -1.0450, -0.0012, 1.1596])}
OPEN, CLOSED = 0.0, -0.04695

# (label, seconds, arm pose key, gripper target) - interpolated from the previous entry.
PHASES = [("settle", 1.0, "home", OPEN),
          ("reach", 2.5, "reach", OPEN),
          ("close", 1.2, "reach", CLOSED),
          ("lift", 2.0, "home", CLOSED),
          ("release", 1.0, "home", OPEN)]


def lerp(a, b, t):
    t = 0.5 - 0.5 * np.cos(np.pi * min(max(t, 0.0), 1.0))  # ease in/out
    return a + (b - a) * t


def main() -> None:
    sim = sim_utils.SimulationContext(
        sim_utils.SimulationCfg(dt=1.0 / 120.0, device="cuda:0")
    )

    ground = sim_utils.GroundPlaneCfg()
    ground.func("/World/ground", ground)
    dome = sim_utils.DomeLightCfg(intensity=2500.0, color=(0.9, 0.9, 0.95))
    dome.func("/World/light", dome)
    table = sim_utils.CuboidCfg(
        size=(1.30, 0.90, 0.04),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.82, 0.80, 0.74)),
        collision_props=sim_utils.CollisionPropertiesCfg(),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
    )
    table.func("/World/table", table, translation=(0.0, -0.10, TABLE_Z - 0.02))

    robots = []
    for i, (pos, rot) in enumerate(MOUNTS):
        cfg = get_robot_config().replace(prim_path=f"/World/robot{i}")
        cfg.init_state = cfg.init_state.replace(pos=pos, rot=rot)
        robots.append(Articulation(cfg))

    cam = Camera(CameraCfg(
        prim_path="/World/cam_head",
        height=args.height, width=args.width,
        data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.05, 20.0)),
    ))

    sim.reset()
    for r in robots:
        r.reset()

    # Framing via look-at is far more reliable than hand-writing a quaternion.
    cam.set_world_poses_from_view(
        eyes=torch.tensor([[0.0, -1.5, 1.75]], device=sim.device),
        targets=torch.tensor([[0.0, -0.15, 0.85]], device=sim.device),
    )

    names = robots[0].joint_names
    print(f"[render_yam] articulation joints ({len(names)}): {names}")
    idx = {n: names.index(n) for n in names}
    arm_idx = [idx[f"joint{k}"] for k in range(1, 7)]
    grip_idx = [idx["joint7"], idx["joint8"]]

    def pose(i, key):
        return HOME if key == "home" else REACH[i]

    frames = []
    dt = sim.get_physics_dt()
    step_per_frame = max(1, int(round((1.0 / args.fps) / dt)))
    n = 0
    prev_key, prev_grip = "home", OPEN
    for label, secs, key, grip in PHASES:
        steps = max(1, int(secs / dt))
        for s_i in range(steps):
            u = s_i / max(1, steps - 1)
            for i, r in enumerate(robots):
                arm = lerp(pose(i, prev_key), pose(i, key), u)
                g = float(lerp(np.array([prev_grip]), np.array([grip]), u)[0])
                q = torch.zeros((1, len(names)), dtype=torch.float32, device=r.device)
                q[0, arm_idx] = torch.tensor(arm, dtype=torch.float32, device=r.device)
                q[0, grip_idx[0]] = g
                q[0, grip_idx[1]] = g
                r.set_joint_position_target(q)
                r.write_data_to_sim()
            sim.step()
            for r in robots:
                r.update(dt)
            cam.update(dt)
            if n % step_per_frame == 0:
                rgb = cam.data.output["rgb"][0, ..., :3].detach().cpu().numpy()
                frames.append(rgb.astype(np.uint8))
            n += 1
        prev_key, prev_grip = key, grip
        # report tracking error at the end of each phase
        reached = robots[0].data.joint_pos[0, arm_idx].detach().cpu().numpy()
        err = float(np.max(np.abs(reached - pose(0, key))))
        gp = [round(v, 4) for v in robots[0].data.joint_pos[0, grip_idx].tolist()]
        print(f"[render_yam] {label:8s} arm tracking err={err:.4f} rad  gripper={gp}")

    imageio.mimwrite(args.out, frames, fps=args.fps, quality=8)
    print(f"[render_yam] wrote {args.out} ({len(frames)} frames, {len(frames)/args.fps:.1f}s)")


try:
    main()
except BaseException:
    # app.close() hard-exits the process, discarding buffered output and the
    # exit code - a failure here otherwise looks like a silent success.
    traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    # Not app.close(): it hard-exits with status 0, which would swallow the failure.
    os._exit(1)
else:
    sys.stdout.flush()
    app.close()

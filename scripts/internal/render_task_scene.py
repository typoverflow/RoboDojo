#!/usr/bin/env python3
"""Render a real RoboDojo task scene for any embodiment, without a policy server.

This builds the actual TaskEnv - real scene, real objects, real task cameras - by
mirroring the env_cfg assembly in src/eval_client/main.py and the reset sequence in
EvalEnv.reset()/setup_scene(), then drives a scripted joint trajectory and writes one
mp4 per camera. No policy server, no XPolicyLab, no conda, so it works for embodiment
bring-up before any policy exists.

Mirroring EvalEnv.reset() is what makes the scene appear at all: TaskEnv.reset() ends
with reload_envs(), which parks the table off-screen and relocates stale rigid bodies.
Only set_saved_layout() + apply_saved_poses() put the table and objects where the task
wants them, so a bare env.reset() renders the arms over an empty stage.

    .venv/bin/python scripts/internal/render_task_scene.py --task stack_bowls --env-cfg yam
    .venv/bin/python scripts/internal/render_task_scene.py --task stack_bowls --env-cfg arx_x5
"""
import argparse
import faulthandler
import importlib
import os
import pathlib
import sys
import time
import traceback

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

ap = argparse.ArgumentParser()
ap.add_argument("--task", default="stack_bowls")
ap.add_argument("--env-cfg", dest="env_cfg", default="yam")
ap.add_argument("--out-dir", default=str(REPO / "task_render"))
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--layout", type=int, default=0, help="eval layout id (doubles as the env seed)")
ap.add_argument("--seed", type=int, default=0, help="eval-layout seed directory under Assets/Eval_Layout")
ap.add_argument("--cycles", type=int, default=2, help="open/close gripper cycles to render")
ap.add_argument("--hold-steps", type=int, default=45, help="sim steps per trajectory segment")
ap.add_argument("--capture-every", type=int, default=3, help="capture one frame every N sim steps")
ap.add_argument("--no-capture", action="store_true", help="skip all render/capture (physics timing only)")
ap.add_argument("--watchdog", type=int, default=900,
                help="dump all thread stacks and abort if any phase exceeds this many seconds (0 disables)")
ap.add_argument("--fast-render", action="store_true",
                help="override sim.render with a cheap preset (no GI/reflections/translucency, no AA, "
                     "performance mode). Use to tell an expensive first RTX frame apart from a hung one.")
ap.add_argument("--reach", action="store_true",
                help="instead of only cycling the gripper in place, solve IK with cuRobo for a "
                     "pre-grasp above a task object per arm and drive there, then grasp and lift. "
                     "This is what exercises the action_type=='ee' path an eval actually uses.")
ap.add_argument("--heartbeat", type=int, default=30,
                help="print an elapsed-time line every N seconds so a long blocking call still shows "
                     "progress (0 disables)")
args = ap.parse_args()

FAST_RENDER = {
    "enable_translucency": False,
    "enable_reflections": False,
    "enable_global_illumination": False,
    "antialiasing_mode": "Off",
    "rendering_mode": "performance",
}

# Isaac Kit blocks on an interactive EULA prompt otherwise.
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
os.environ.setdefault("ROBODOJO_RUN_ID", "render_task_scene")


def watchdog(seconds: int | None = None):
    """Arm/re-arm the stall detector. Without it a hung render is indistinguishable
    from a slow one, and Isaac takes minutes to boot even when healthy."""
    if not args.watchdog:
        return
    faulthandler.cancel_dump_traceback_later()
    faulthandler.dump_traceback_later(seconds or args.watchdog, exit=True)


def start_heartbeat():
    """A blocking Kit render prints nothing at all, so an expensive frame and a deadlock
    look identical in the log. This at least timestamps the wait."""
    if not args.heartbeat:
        return
    import threading

    started = time.time()

    def beat():
        while True:
            time.sleep(args.heartbeat)
            print(f"[render] ... alive, {time.time() - started:.0f}s elapsed", flush=True)

    threading.Thread(target=beat, daemon=True).start()


faulthandler.enable()
watchdog(1800)  # app boot

from isaaclab.app import AppLauncher  # noqa: E402

app = AppLauncher(headless=True, enable_cameras=True).app

import imageio.v2 as imageio  # noqa: E402
import numpy as np  # noqa: E402
from omegaconf import OmegaConf  # noqa: E402

from env.global_configs import BENCHMARK, ENV_CONFIG_PATH, ROOT_DIR  # noqa: E402
from env.robot_manager.control_manager import MetaControl  # noqa: E402
from env.seed_manager.seed_manager import SeedManager  # noqa: E402
from utils.load_file import load_yaml  # noqa: E402
from utils.pipeline_utils import process_config, process_randomization  # noqa: E402

task_registry = importlib.import_module(f"task.{BENCHMARK}.task_registry")
BENCHMARK_PATH = os.path.join(ROOT_DIR, "task", BENCHMARK)


def build_env_cfg(task_name, env_cfg_name, num_envs=1):
    """Mirror of the env_cfg assembly in src/eval_client/main.py, minus deploy_cfg."""
    eval_cfg = load_yaml(os.path.join(ENV_CONFIG_PATH, env_cfg_name + ".yml"))
    eval_cfg["task_name"] = task_name
    eval_cfg["num_envs"] = num_envs
    eval_cfg["device_id"] = 0
    eval_cfg["eval_batch"] = False
    eval_cfg["policy_name"] = "render_task_scene"
    eval_cfg["additional_info"] = ""
    eval_cfg["seed"] = args.seed
    eval_cfg["physx_monitor_enabled"] = False

    cfg = OmegaConf.create({
        "sim": load_yaml(os.path.join(ENV_CONFIG_PATH, "sim", eval_cfg["config"]["sim"] + ".yml")),
        "scene": load_yaml(os.path.join(ENV_CONFIG_PATH, "scene", eval_cfg["config"]["scene"] + ".yml")),
        "camera": load_yaml(os.path.join(ENV_CONFIG_PATH, "camera", eval_cfg["config"]["camera"] + ".yml")),
        "robot": load_yaml(os.path.join(ENV_CONFIG_PATH, "robot", eval_cfg["config"]["robot"] + ".yml")),
        "task_env": load_yaml(task_registry.task_config_path(os.path.join(BENCHMARK_PATH, "config"), task_name)),
        "eval_cfg": eval_cfg,
    })
    OmegaConf.update(cfg, "sim.scene.num_envs", num_envs, force_add=True)
    OmegaConf.update(cfg, "eval_cfg.num_envs", num_envs, force_add=True)
    cfg = process_randomization(cfg)
    cfg, _eval_num = process_config(cfg, task_name=task_name)
    OmegaConf.update(cfg, "camera.default_frequency", eval_cfg["observation"].get("collect_freq", 0), force_add=True)
    cfg.sim.seed = [args.layout for _ in range(num_envs)]
    if args.fast_render:
        for key, value in FAST_RENDER.items():
            OmegaConf.update(cfg, f"sim.render.{key}", value, force_add=True)
        print(f"[render] fast-render preset: {FAST_RENDER}", flush=True)
    return cfg


def make_control(env, arm_targets, gripper_norm):
    """Build one MetaControl the same way EvalEnv.take_action_batch does for
    action_type == "joint": gripper_norm is in [0, 1] and is mapped through the
    robot's gripper_scale/sign, then mirrored onto the mimic joint.
    """
    rm = env.robot_manager
    control_info = {}
    for i, robot in enumerate(rm.robot_list):
        if robot.type != "target":
            continue
        control_info[rm.process_name(robot.arm_name)] = {"position": list(arm_targets[i])}

        key = rm.process_name(robot.gripper_name)
        if robot.ee_type == "gripper":
            val = float(np.clip(gripper_norm, 0, 1))
            lo, hi = robot.gripper_scale[0], robot.gripper_scale[1]
            if robot.gripper_move["sign"] == 1:
                val = val * (hi - lo) + lo
            else:
                val = (1 - val) * (hi - lo) + lo
            mimic = robot.gripper_move["mimic"]
            control_info[key] = {"position": [val, val * mimic[1] + mimic[2]]}
    return MetaControl(control_info)


def current_arm_targets(env):
    """Read each target arm's current joint positions for env 0."""
    rm = env.robot_manager
    out = {}
    for i, robot in enumerate(rm.robot_list):
        if robot.type != "target":
            continue
        art = rm.robot_key[i]
        out[i] = art.data.joint_pos[0, robot.arm_joint_indices].detach().cpu().numpy().copy()
    return out


def grab_frames(env):
    """One RGB frame per task camera for env 0, as uint8 HxWx3.

    env.render() before capture_manager.step() is the eval path: EvalEnv.get_obs_batch()
    renders first, then reads the annotators. Without the render the annotators are never
    fed, which is what made an earlier version of this script appear to hang on the first
    get_data() rather than return a frame.

    A standalone isaaclab Camera was tried as a third-person view and is deliberately not
    offered: creating one before the first SimulationContext.reset() makes that reset's
    render never return once the task scene is populated (reproduced on both yam and
    arx_x5, >20 min, killed). cam_head already frames the whole workspace.
    """
    env.render()
    frames = {}
    data = env.capture_manager.step(env_ids=[0])
    names = env.camera_manager.camera_names[0]
    for cam_idx, cam_data in enumerate(data):
        for annotator, env_list in cam_data.items():
            if annotator != "rgb":
                continue
            img = np.asarray(env_list[0]["data"])
            if img.ndim == 3 and img.shape[2] >= 3:
                key = names[cam_idx] if cam_idx < len(names) else f"cam{cam_idx}"
                frames[key] = np.ascontiguousarray(img[..., :3]).astype(np.uint8)
    return frames


# RoboDojo's EE frame has +x along the tool axis and +y along the jaw axis, so a
# top-down grasp is EE +x = world -z with the jaws left/right: columns [x, y, z].
TOP_DOWN_ROT = np.array([[0.0, 0.0, 1.0],
                         [0.0, 1.0, 0.0],
                         [-1.0, 0.0, 0.0]])

# Rolls about the tool axis to try, in order, before declaring a pre-grasp unreachable.
# A single fixed roll is not a fair reachability test: measured over the task workspace,
# YAM reaches 9/28 top-down cells at roll 0 but 14/28 given roll freedom (x5: 12/28 either
# way). Holding roll at 0 therefore reports "IK FAILED" at points the arm can reach, and a
# policy emitting full EE poses is under no such constraint.
GRASP_ROLLS_DEG = [0, 30, -30, 60, -60, 90, -90]


def top_down_quat(roll_deg):
    """Top-down grasp orientation, rolled about the EE tool axis (+x)."""
    import transforms3d as t3d

    c, s = np.cos(np.radians(roll_deg)), np.sin(np.radians(roll_deg))
    roll = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    return t3d.quaternions.mat2quat(TOP_DOWN_ROT @ roll).tolist()


def target_arms(env):
    """The `target` robots, in robot_list order."""
    return [(i, r) for i, r in enumerate(env.robot_manager.robot_list) if r.type == "target"]


def ik_round_trip(env):
    """Ask cuRobo to solve IK for each arm's own current EE pose.

    The solution should reproduce the joints we started from. This is the cheapest end
    to end check of the cuRobo config: robot yml, joint order, frame_bias, and the
    delta_matrix that maps ee_link to the RoboDojo EE convention. A wrong delta_matrix
    still "succeeds" - it just solves for a different pose - so report the pose error,
    not just the status.
    """
    rm = env.robot_manager
    ok = True
    for i, robot in target_arms(env):
        pose = rm.get_delta_endpose(robot, env_idx_list=[0])[0]
        q_now = rm.get_joint(robot, env_idx_list=[0])[0]
        result = rm.solve_ik(target_pose=pose, env_idx=0, robot=robot)
        if result["status"] != "Success":
            print(f"[ik] arm{i} round-trip FAILED: solver returned {result['status']}", flush=True)
            ok = False
            continue
        q_ik = np.asarray(result["joint_value"], dtype=float)
        joint_err = float(np.abs(q_ik - q_now).max())
        # Joint error alone is misleading (the arm is redundant-ish and IK may pick
        # another branch), so re-check in task space by driving FK through the sim later;
        # here at least report both the joint delta and the seed pose.
        print(f"[ik] arm{i} round-trip OK  max|dq|={joint_err:.4f} rad  "
              f"pose={np.round(pose, 4).tolist()}", flush=True)
        if joint_err > 0.15:
            print(f"[ik] arm{i} WARNING: IK returned a noticeably different branch "
                  f"(max|dq|={joint_err:.4f} rad)", flush=True)
    return ok


def scene_object_poses(env):
    """World-frame positions of the task's rigid objects, as {name: (pos, quat)}."""
    out = {}
    for key, obj in env.scene_manager.get_objects(env_ids=[0], object_type="rigid").items():
        try:
            pos, quat = obj.get_world_pose()
        except Exception as exc:  # object types without a rigid view
            print(f"[reach] skipping {key}: {exc}", flush=True)
            continue
        pos = np.asarray(pos, dtype=float).reshape(-1)[:3]
        quat = np.asarray(quat, dtype=float).reshape(-1)[:4]
        out[key] = (pos, quat)
    return out


def pre_grasp_targets(env, clearance=0.06):
    """One pre-grasp EE pose per arm: straight above a task object, tool pointing down.

    Each arm takes the object nearest to it in x, so the two arms do not fight over the
    same one. The pose is the ee_link origin (that is what get_delta_endpose reports),
    so the target height adds `gripper_bias` - the ee_link-to-grasp-point distance along
    the tool axis - on top of the clearance. Without it the fingertips are commanded a
    whole gripper length into the table and IK simply fails.
    Returns {robot_list index: [x, y, z, qw, qx, qy, qz]}.
    """
    objects = scene_object_poses(env)
    if not objects:
        print("[reach] no rigid objects in the scene; nothing to reach for", flush=True)
        return {}
    for name, (pos, _) in sorted(objects.items()):
        print(f"[reach] object {name} at {np.round(pos, 4).tolist()}", flush=True)

    # Assign globally-closest (arm, object) pairs rather than per-arm nearest, which can
    # hand one arm a target across the table that neither embodiment can reach.
    arms = target_arms(env)
    pairs = sorted(
        ((float(np.linalg.norm(pos[:2] - np.asarray(robot.entity_origin_pose[:2], dtype=float))), i, name)
         for i, robot in arms
         for name, (pos, _) in objects.items()),
        key=lambda t: t[0],
    )
    taken_arms, taken_objs, targets = set(), set(), {}
    for dist, i, name in pairs:
        if i in taken_arms or name in taken_objs:
            continue
        taken_arms.add(i)
        taken_objs.add(name)
        robot = dict(arms)[i]
        pos = objects[name][0]
        z = float(pos[2]) + float(robot.gripper_bias) + clearance
        targets[i] = [float(pos[0]), float(pos[1]), z] + top_down_quat(0)
        print(f"[reach] arm{i} (root {np.round(robot.entity_origin_pose[:2], 2).tolist()}) -> "
              f"{name} at {dist:.3f} m, pre-grasp z={z:.4f} "
              f"(gripper_bias={robot.gripper_bias:.4f})", flush=True)
    return targets


def solve_arm_targets(env, ee_targets, fallback):
    """Solve IK for each arm, retrying at other tool-axis rolls before giving up.

    Mutates ee_targets in place so a roll that solved is reused by the next waypoint and
    reported by report_ee_error, rather than comparing against a pose we never commanded.
    Falls back to the arm's current joints when no roll solves.
    """
    rm = env.robot_manager
    out = dict(fallback)
    for i, robot in target_arms(env):
        if i not in ee_targets:
            continue
        pos = list(ee_targets[i][:3])
        for roll in GRASP_ROLLS_DEG:
            pose = pos + top_down_quat(roll)
            result = rm.solve_ik(target_pose=pose, env_idx=0, robot=robot)
            if result["status"] == "Success":
                ee_targets[i] = pose
                out[i] = np.asarray(result["joint_value"], dtype=float)
                print(f"[reach] arm{i} IK ok at roll {roll:+d} deg -> "
                      f"q={np.round(out[i], 4).tolist()}", flush=True)
                break
        else:
            print(f"[reach] arm{i} IK FAILED at {np.round(pos, 4).tolist()} for every roll "
                  f"in {GRASP_ROLLS_DEG}", flush=True)
    return out


def report_ee_error(env, ee_targets):
    """How close the arms actually got, in task space. The number that matters."""
    rm = env.robot_manager
    for i, robot in target_arms(env):
        if i not in ee_targets:
            continue
        reached = rm.get_delta_endpose(robot, env_idx_list=[0])[0]
        want = np.asarray(ee_targets[i], dtype=float)
        pos_err = float(np.linalg.norm(np.asarray(reached[:3]) - want[:3]))
        print(f"[reach] arm{i} position error {pos_err * 1000:.1f} mm "
              f"(target {np.round(want[:3], 4).tolist()}, "
              f"reached {np.round(reached[:3], 4).tolist()})", flush=True)


def dump_stage(env, limit=40):
    """List what actually made it into env_0. Cheaper than inferring scene contents
    from pixels when a render comes back empty."""
    from isaacsim.core.utils.stage import get_current_stage

    stage = get_current_stage()
    root = stage.GetPrimAtPath("/World/envs/env_0")
    if not root or not root.IsValid():
        print("[render] /World/envs/env_0 does not exist")
        return
    children = [c.GetName() for c in root.GetChildren()]
    print(f"[render] /World/envs/env_0 has {len(children)} children: {children[:limit]}")


def main() -> None:
    start_heartbeat()
    cfg = build_env_cfg(args.task, args.env_cfg)
    task_name, task_class = task_registry.load_task_class(args.task)
    print(f"[render] task={task_name} env_cfg={args.env_cfg} robot={cfg.eval_cfg['config']['robot']}", flush=True)

    seed_manager = SeedManager(cfg.eval_cfg)
    seed_manager.init_eval()
    print(f"[render] {len(seed_manager.seed_list)} eval layouts available; using layout {args.layout}", flush=True)

    env = task_class(cfg, app)

    # --- EvalEnv.reset() / setup_scene(), minus the policy client -------------------
    # set_saved_layout must precede env.reset(): reset launches the sim, whose gym.make
    # runs _post_setup_scene -> scene_manager.initialize(), and that reads the saved
    # layout to decide what to spawn. Set it afterwards and the scene comes up empty.
    env.scene_manager.layout_manager.set_saved_layout(0, seed_manager.get_seed_scene_info(args.layout))

    watchdog(1200)
    t0 = time.time()
    env.reset(seed=[args.layout])
    print(f"[render] env.reset() done in {time.time() - t0:.1f}s", flush=True)

    t0 = time.time()
    env.scene_manager.apply_saved_poses(env_idx_list=[0])
    env.robot_manager.set_origin_endpose()
    env.robot_manager.set_robot_init_state()
    print(f"[render] apply_saved_poses() done in {time.time() - t0:.1f}s", flush=True)
    dump_stage(env)

    # Settle exactly the way EvalEnv.setup_scene() does. The first render compiles
    # materials and is far more expensive than the rest; time them separately so a
    # slow first frame is not mistaken for a slow steady state.
    watchdog(1200)
    t0 = time.time()
    env.render()
    print(f"[render] first render(): {time.time() - t0:.1f}s", flush=True)
    t0 = time.time()
    for _ in range(9):
        env.render()
    print(f"[render] next 9 renders: {time.time() - t0:.1f}s", flush=True)
    t0 = time.time()
    for idx in range(200):
        env.sim_step()
        if idx % 5 == 0:
            env.render()
    print(f"[render] 200-step settle: {time.time() - t0:.1f}s", flush=True)

    rm = env.robot_manager
    targets = current_arm_targets(env)
    grip_idx = {i: r.gripper_joint_indices for i, r in enumerate(rm.robot_list) if r.type == "target"}
    print(f"[render] target arms: {sorted(targets)}  gripper joint indices: {grip_idx}", flush=True)

    buffers = {}
    stats = {"ctrl": 0.0, "sim": 0.0, "cap": 0.0}

    def drive(label, q_from, q_to, grip, steps):
        """Interpolate the arms from q_from to q_to over `steps` sim steps at gripper
        command `grip`, capturing frames. Returns the pose actually commanded last."""
        watchdog()
        t_seg = time.time()
        for step in range(steps):
            alpha = (step + 1) / steps
            now = {i: q_from[i] + (q_to[i] - q_from[i]) * alpha for i in q_from}
            t0 = time.time()
            env.step([make_control(env, now, grip)])
            t1 = time.time()
            env.sim_step(render=False)
            t2 = time.time()
            if (not args.no_capture) and (step % args.capture_every) == 0:
                for key, img in grab_frames(env).items():
                    buffers.setdefault(key, []).append(img)
            t3 = time.time()
            stats["ctrl"] += t1 - t0
            stats["sim"] += t2 - t1
            stats["cap"] += t3 - t2
        print(f"[render] segment {label} took {time.time() - t_seg:.1f}s "
              f"(ctrl={stats['ctrl']:.1f}s sim={stats['sim']:.1f}s cap={stats['cap']:.1f}s)", flush=True)
        for i, r in target_arms(env):
            gp = rm.robot_key[i].data.joint_pos[0, r.gripper_joint_indices].detach().cpu().numpy()
            print(f"[render] {label:10s} arm{i} gripper={np.round(gp, 5).tolist()}", flush=True)
        return q_to

    if args.reach:
        watchdog(600)
        ik_round_trip(env)
        pre = pre_grasp_targets(env)

        q_home = current_arm_targets(env)
        # Solve the pre-grasp first: solve_arm_targets rewrites `pre` with the roll that
        # actually solved, so descending from a copy made earlier would change orientation
        # mid-trajectory.
        q_pre = solve_arm_targets(env, pre, q_home)
        grasp = {i: list(p) for i, p in pre.items()}
        for i in grasp:
            grasp[i][2] -= 0.06  # descend by the clearance, onto the object
        q_grasp = solve_arm_targets(env, grasp, q_pre)
        lift = {i: list(p) for i, p in pre.items()}

        drive("approach", q_home, q_pre, 1.0, args.hold_steps * 2)
        report_ee_error(env, pre)
        drive("descend", q_pre, q_grasp, 1.0, args.hold_steps)
        report_ee_error(env, grasp)
        drive("grasp", q_grasp, q_grasp, 0.0, args.hold_steps)
        drive("lift", q_grasp, q_pre, 0.0, args.hold_steps)
        report_ee_error(env, lift)
        drive("release", q_pre, q_pre, 1.0, args.hold_steps)
        drive("retract", q_pre, q_home, 1.0, args.hold_steps * 2)
    else:
        # Alternate the gripper open/closed while the arms hold their reset pose, so the
        # finger travel is unambiguous against the real scene objects.
        for _ in range(args.cycles):
            drive("open", targets, targets, 1.0, args.hold_steps)
            drive("close", targets, targets, 0.0, args.hold_steps)

    watchdog(600)
    os.makedirs(args.out_dir, exist_ok=True)
    if not buffers and not args.no_capture:
        raise SystemExit("No RGB frames captured - check camera config annotators.")
    for key, frames in buffers.items():
        path = os.path.join(args.out_dir, f"{args.task}_{args.env_cfg}_{key}.mp4")
        imageio.mimwrite(path, frames, fps=args.fps, quality=8)
        # A uniformly dark or uniformly flat clip renders "successfully" and shows
        # nothing, so report the statistic that distinguishes the two.
        stack = np.stack(frames)
        print(f"[render] wrote {path} ({len(frames)} frames, "
              f"mean={stack.mean():.1f} std={stack.std():.1f})", flush=True)

    env.close()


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
    faulthandler.cancel_dump_traceback_later()
    sys.stdout.flush()
    sys.stderr.flush()
    # app.close() has been seen to hang for hours after a successful run on this box.
    os._exit(0)

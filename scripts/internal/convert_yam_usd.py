#!/usr/bin/env python3
"""Convert the YAM URDF into Assets/Robots/yam/YAM.usd for Isaac Sim.

Run from the repo root with the project venv:
    .venv/bin/python scripts/internal/convert_yam_usd.py

Requires the collision-annotated URDF from scripts/internal/prepare_yam_urdf.py.
"""
import argparse
import pathlib
import sys
import traceback

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from _yam_paths import yam_dir  # noqa: E402

YAM = yam_dir()

parser = argparse.ArgumentParser()
parser.add_argument("--urdf", default=str(YAM / "yam_robodojo.urdf"))
parser.add_argument("--usd-name", default="YAM.usd")
parser.add_argument("--force", action="store_true", help="reconvert even if the USD exists")
args = parser.parse_args()

import os  # noqa: E402

# Isaac Kit blocks on an interactive EULA prompt otherwise; scripts/install.sh
# sets the same variable for its IsaacLab step.
os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

from isaaclab.app import AppLauncher  # noqa: E402

app = AppLauncher(headless=True).app

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402


def build_cfg() -> UrdfConverterCfg:
    """Only pass fields this IsaacLab version actually declares."""
    fields = set(UrdfConverterCfg.__dataclass_fields__)
    kw = {
        "asset_path": args.urdf,
        "usd_dir": str(YAM),
        "usd_file_name": args.usd_name,
        "force_usd_conversion": True if args.force else False,
        # The arm is bolted to its mount; RoboDojo also sets fix_root_link in
        # env/robot_manager/robot_config/yam.py.
        "fix_base": True,
        # MUST stay False: the wrist camera hangs off `gripper` through fixed joints and
        # robot_config.yml mounts cam_wrist on the `camera` link. Merging fixed joints
        # would collapse that prim and the wrist camera would have nothing to attach to.
        "merge_fixed_joints": False,
        "self_collision": True,
        # Stays convex_hull. convex_decomposition looks like the right answer for the
        # U-shaped palm, but measured here it is unusable: PhysX hit 16 GB RSS and
        # 63 min of CPU without finishing 60 sim steps of stack_bowls. The finger jam
        # it was meant to fix is really a self-collision problem - the URDF ships no
        # collision geometry, so prepare_yam_urdf.py mirrors the visual meshes and
        # adjacent gripper links overlap at rest. dual_yam.yml turns self-collision
        # off instead; author real collision meshes if it ever needs to be on.
        "collider_type": "convex_hull",
        # joint_drive defaults to JointDriveCfg(), whose gains.stiffness is MISSING;
        # cfg.validate() rejects that before any conversion happens. None for both
        # gains keeps the values parsed from the URDF - RoboDojo overrides them at
        # runtime through the ImplicitActuatorCfg in robot_config/yam.py.
        "joint_drive": UrdfConverterCfg.JointDriveCfg(
            gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=None, damping=None)
        ),
    }
    cfg_kwargs = {k: v for k, v in kw.items() if k in fields}
    dropped = sorted(set(kw) - set(cfg_kwargs))
    if dropped:
        print(f"[convert_yam] not supported by this IsaacLab, skipped: {dropped}")
    unset = sorted(fields - set(cfg_kwargs))
    print(f"[convert_yam] using defaults for: {unset}")
    return UrdfConverterCfg(**cfg_kwargs)


def main() -> None:
    urdf = pathlib.Path(args.urdf)
    if not urdf.is_file():
        raise SystemExit(f"URDF not found: {urdf}\nRun scripts/internal/prepare_yam_urdf.py first.")

    print(f"[convert_yam] urdf : {urdf}")
    cfg = build_cfg()
    converter = UrdfConverter(cfg)
    out = pathlib.Path(converter.usd_path)
    print(f"[convert_yam] usd  : {out}")
    if not out.is_file():
        raise SystemExit("Conversion reported success but no USD was written.")
    print(f"[convert_yam] size : {out.stat().st_size / 1e6:.1f} MB")

    # Report what actually landed in the stage so joint/link names can be checked
    # against Assets/Robots/yam/robot_config.yml before anything else is run.
    from pxr import Usd, UsdPhysics
    stage = Usd.Stage.Open(str(out))
    joints, links = [], []
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint):
            joints.append(prim.GetName())
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            links.append(prim.GetName())
    print(f"[convert_yam] rigid bodies ({len(links)}): {sorted(links)}")
    print(f"[convert_yam] joints ({len(joints)}): {sorted(joints)}")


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

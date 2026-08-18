# YAM embodiment (I2RT YAM) — setup and status

Adds the **I2RT YAM** arm as a RoboDojo embodiment alongside ARX X5, as a bimanual
`dual_yam` config that reuses the existing `dual_x5` mounts and table so the current task
suite applies unchanged.

For a *new* arm, start from **[docs/porting_embodiments.md](porting_embodiments.md)** — the
generalized checklist, verification ladder, and trap list distilled from this bring-up. This
file is the worked example with the concrete numbers.

Tasks needed no changes: across all 54 files in `task/RoboDojo/tasks/` the only robot
references are the generic `left_arm` / `right_arm` tags, and no joint or link name is
hardcoded outside `env/robot_manager/robot_config/*.py`.

## ⚠️ Requires a render-capable GPU

Isaac's RTX renderer needs an RTX-class card (RTX A6000, L40S, RTX 4090, …); H100/A100 are
compute-only and fail with all GPUs inactive in Omniverse's device table plus Vulkan
`ERROR_DEVICE_LOST`.

Everything below was run on an **L40S** box. Isaac boots in ~40 s there once the shader
cache is warm (the "5-6 min per invocation" in earlier notes was a cold first run).

## Setup

```bash
bash scripts/install.sh -i                       # uv venv at .venv, Isaac Sim, IsaacLab, curobo
bash scripts/init_assets.sh                      # RoboDojo assets (preserves Assets.local/)
bash scripts/internal/fetch_yam_assets.sh        # 1. vendored I2RT meshes + URDFs
python utils/update_embodiment_config_path.py    # 2. curobo_tmp.yml -> curobo.yml
.venv/bin/python scripts/internal/convert_yam_usd.py    # 3. URDF -> Assets/Robots/yam/YAM.usd
.venv/bin/python scripts/internal/gen_yam_spheres.py    # 4. curobo collision spheres
.venv/bin/python scripts/internal/style_yam_usd.py      # 5. surface materials (see below)
```

Then paste the sphere block from step 4 into `Assets.local/Robots/yam/curobo_tmp.yml`
(replacing `collision_spheres: {}`) and re-run `update_embodiment_config_path.py`. This is
already done in-tree — `curobo_tmp.yml` carries spheres for 9 links.

Validate the config without Isaac:

```bash
bash scripts/robodojo.sh doctor --skip-isaac --skip-conda --skip-policy --env-cfg yam
```

Render inside a real task scene (real objects, real task cameras, cuRobo IK; no policy
server, no XPolicyLab, no conda):

```bash
.venv/bin/python scripts/internal/render_task_scene.py --task stack_bowls --env-cfg yam --reach
```

Then a real eval:

```bash
bash scripts/robodojo.sh eval --env-cfg yam --task stack_bowls \
  --policy-dir XPolicyLab/policy/<POLICY> --ckpt <CKPT> --policy-env <ENV> --eval-num 1
```

## Bring-up: what was broken and what fixed it

### 1. `convert_yam_usd.py` never produced a USD, and reported success

`UrdfConverterCfg.joint_drive` defaults to `JointDriveCfg()`, whose `gains.stiffness` is
`MISSING`. `AssetConverterBase.__init__` calls `cfg.validate()` *before* any conversion
work, so it raised

```
TypeError: Missing values detected in object UrdfConverterCfg for the following fields:
  - joint_drive.gains.stiffness
```

every time — no `YAM.usd`, not even the `.asset_hash` / `config.yaml` the converter writes
into `usd_dir`. This was a 100% failure, not an environment problem.

It looked like success because the `TypeError` propagated into `finally: app.close()`, and
Isaac's `app.close()` **hard-exits the process**, discarding the buffered traceback *and*
the non-zero exit code. The run printed nothing and exited 0.

Fix: pass `joint_drive` explicitly with `PDGainsCfg(stiffness=None, damping=None)` —
IsaacLab's own idiom (`test_spawn_from_files.py`) for "take the drive gains from the URDF".
Correct here because `robot_config/yam.py` overrides gains at runtime via
`ImplicitActuatorCfg`.

### 2. Failures in these scripts were indistinguishable from success

Same root cause as above, and it affects every Isaac script using the
`try: main() / finally: app.close()` shape. `convert_yam_usd.py`, `render_yam_demo.py` and
`render_task_scene.py` now print and flush the traceback **before** `app.close()`, then
`os._exit(1)`. Note `raise SystemExit(1)` after `app.close()` does *not* work — the hard
exit happens first and the process still reports 0.

### 3. `d405` is not a valid camera type — every task crashed at camera init

`robot_config.yml` declared `type: d405`, but `camera_manager.REAL_MAP` only knows
`Gemini_345Lg`, `third_view`, `d435`, `large_d435`:

```
ValueError: Camera type d405 not found in template map.
```

Fix: use `d435`, which is what x5 uses. The real D405 has a wider FOV, so if wrist-camera
intrinsics need to match hardware, add a proper `D405` entry to `env_cfg/camera/template.py`
rather than leaving `d435`.

### 4. The gripper could not open — self-collision on mirrored visual meshes

Measured tip separation across a scripted trajectory: the gripper sat at 48–55 mm the whole
time and never reached the 101.1 mm open position, resting against the `-0.04695` hard
joint limit rather than being driven there.

Cause: the upstream URDF ships **no `<collision>` geometry at all**, so
`prepare_yam_urdf.py` mirrors the visual meshes into collision. Adjacent gripper links then
overlap at rest, and with self-collision on PhysX pushes them apart and pins joint7/joint8
about 34 mm short of open.

Fix: `enabled_self_collisions: False` on both arms in `env_cfg/robot/dual_yam.yml` (applied
at `robot_manager.py:614`). x5 keeps self-collision **on** because its collision meshes are
authored; YAM's are not. Turn this back on only after authoring real collision geometry.

Full stroke both directions is confirmed in the real `stack_bowls` env — commanded open
reads back `gripper=[0.0, 0.0]`, commanded closed converges toward `-0.04695`.

### 5. `--env-cfg yam` had no eval layouts at all

`SeedManager.init_eval` resolves layouts from
`Assets/Eval_Layout/RoboDojo/<config_name>/<seed>/`. `yam.yml` sets `config_name: yam`, and
only `arx_x5` layouts exist, so `layout_dir.iterdir()` raised `FileNotFoundError` before
the first episode. **Every YAM eval would have failed at startup.**

Layouts are scene-only — object categories and table poses — and `dual_yam` reuses the
`dual_x5` mounts and table, so they are directly reusable. Fix:

- `SeedManager` reads an optional `layout_config_name`, defaulting to `config_name`, and
  raises a directed error instead of a bare `FileNotFoundError` when the directory is
  missing.
- `env_cfg/yam.yml` sets `layout_config_name: arx_x5`.

`config_name` still keys `eval_result/` paths, so YAM results stay separate from x5's.

`robodojo.sh doctor` now has an **eval layouts (env_cfg)** check that resolves the same
directory and counts the task's layouts, so a new embodiment fails this in a second rather
than minutes into an Isaac run. Verified both ways: removing `layout_config_name` from
`yam.yml` turns that check red.

### 6. cuRobo rejected 100% of YAM IK queries — a static base sphere clipping the table

`action_type: ee` (the `robodojo.sh` default) routes every action through
`robot_manager.solve_ik` → cuRobo. For YAM it failed **always**, including IK for the arm's
own current pose.

`CuroboPlanner` adds a table slab whose top sits at `0.74 - mount_z`, i.e. 25 mm below the
base's mounting face. MORPHIT approximates the flat-bottomed base plate with a sphere whose
bottom lands ~25.6 mm below that face — inherent to covering a box with spheres, and
independent of sphere density (measured 19–30 mm across densities 0.6–3.0). So it pierced
the slab by ~0.6 mm; and because `base` never moves, that phantom contact is present in
*every* configuration.

Isolated by re-solving the same pose with each constraint removed:

| solver config | result |
| :-- | :-- |
| self-collision + table (as shipped) | FAIL |
| self-collision off, table on | FAIL |
| self-collision on, table off | **OK** |
| self-collision off, table off | OK |

then confirmed by dumping cuRobo's own sphere tensor at the home pose: exactly 1 of 61
spheres reached below the slab top, `base` sphere 0, bottom at `-0.0256` vs the slab top at
`-0.0250`.

Fix: drop `base` from `collision_link_names` / `mesh_link_names` (and its
`self_collision_ignore` / `self_collision_buffer` entries) in
`Assets.local/Robots/yam/curobo_tmp.yml`. Excluding a static, table-bolted base is standard
in cuRobo robot configs. It costs base-vs-distal-link self-collision, which the
mirrored-visual collision meshes cannot model faithfully anyway (see §4). x5 keeps its
`base_link` purely because its fit happens to bulge only 6.9 mm, inside the 25 mm
clearance. `gen_yam_spheres.py` now prints the protrusion so a regeneration reports this
rather than silently reintroducing it.

Not changed, but worth knowing: the eval layout puts the table slab centre at `z=0.74` with
thickness `0.05`, so the **real** table top is at `0.765` while cuRobo's slab top is at
`0.74`. cuRobo is therefore 25 mm permissive about the table for *both* embodiments. Moving
it would change x5 planning behaviour, so it is left alone here.

### 7. `solve_ik` never undid `delta_matrix`

Once §6 was fixed, IK still failed for any target in RoboDojo's EE convention. Probed
directly against cuRobo, at three configurations:

| target handed to cuRobo | result |
| :-- | :-- |
| raw `ee_link` (`gripper`) pose | OK, 0.00 mm |
| same pose with `delta_matrix` applied | **FAIL** |
| that pose with `delta_matrix` undone | OK, 0.00 mm |

`get_delta_endpose` reports `world_ee_state` as `quat2mat(ee_quat) @ delta_matrix`, so an
`action_type == "ee"` action carries the delta-applied orientation. cuRobo solves for the
raw `ee_link` frame. `robot_manager.solve_ik` only removed the delta on its
`trans="relative"` branch — which nothing calls — so the live path handed cuRobo an
orientation rotated by `delta_matrix`.

Fix: `solve_ik` now always applies `_trans_from_endlink_to_gripper`. This is a **no-op for
x5** (`delta_matrix` is identity) and franka is never IK-driven (`type: support`,
`need_planner: False`), so YAM is the first embodiment this could affect. Regression check:
x5's IK round-trip error is `0.0003 rad` before and after.

### 8. The wrist camera pointed backwards

`ori: [0, 0, 0]` was a placeholder. The D405 URDF's `camera` link **is** an optical frame:
in the `gripper` frame its `+z` is `(0.423, 0, -0.906)` — down the tool axis (`-z`) toward
the grasp point — its `+x` is `+y` (image right) and its `+y` is image-down. RoboDojo mounts
an Xform whose `-z` is the view direction and `+y` is image-up (USD camera convention), so
the optical→USD conversion is exactly a 180° roll about x.

With `ori: [0,0,0]` the camera looked along `(-0.423, 0, +0.906)`: backwards, up the arm.
Fix: `ori: [180, 0, 0]`. Confirmed by rendering `cam_left_wrist` in `stack_bowls` — the view
looks down at the bowl with the fingers at the bottom centre, matching x5's wrist view.

x5 needs `[0, -80, -90]` instead only because its `camera` link is a mesh frame, not an
optical one.

### 9. The arm rendered as featureless white

The imported arm had no surface materials at all. `UrdfConverterCfg` exposes no material
options and the converter never touches materials, so the Isaac URDF importer bound every
visual mesh to a `DefaultMaterial` carrying **no surface shader and no inputs** — inspected
directly, `ComputeSurfaceSource()` returns nothing for all 13 visual materials. The
renderer falls back to default white.

The upstream URDF *does* declare a per-link `<material>` colour, but they are auto-assigned
CAD-export colours (purple base, orange link1, blue link2, olive link3, …) unrelated to the
real robot, and the importer drops them regardless.

Fix: `scripts/internal/style_yam_usd.py` authors an `OmniPBR` shader on each visual
material — the same MDL x5's USD uses — with a per-link colour/roughness/metallic table.
Run it after `convert_yam_usd.py`, which regenerates the USD and wipes these edits.

```bash
.venv/bin/python scripts/internal/style_yam_usd.py --dry-run          # print the plan
.venv/bin/python scripts/internal/style_yam_usd.py --preset two_tone  # default
.venv/bin/python scripts/internal/style_yam_usd.py --preset dark
```

Verified in a `stack_bowls` render: `cam_head` mean pixel drops 144.4 → 112.1, and the arms
read as dark anodized segments with lighter machined housings instead of a white blockout.

**The colour table is a plausible industrial look, not a match to I2RT's actual livery** —
tune `ANODIZED_DARK` / `MACHINED_ALU` in the script against vendor photos.

**Textures are wired but unverified.** `--texture-set <Assets/Material/material_XXXX>` binds
`diffuse_texture` / `normalmap_texture` / `ORM_texture` and enables OmniPBR's `project_uvw`,
which is the right approach because the STL meshes carry **no `st` primvar** — there are no
UVs to map a texture onto, and triplanar projection generates them at render time. Setting
it does change the rendered albedo, so the material is being re-evaluated, but no pattern
resolves and the output is byte-comparable at `--texture-scale 2` and `20`, which means the
texture is not actually being sampled. No texture-load error appears in the log. Unresolved;
likely candidates are asset-path resolution for the PNG inside the MDL, or a parameter name
that OmniPBR silently ignores. Colour-only styling is unaffected and is what ships.

### 10. Two earlier "known-broken" items were misdiagnoses

The previous version of this doc reported that the task video showed no table or bowls, and
that `capture_manager.step()` "never returned" on this box. Both were bugs in the render
script, not in the box or the embodiment:

- **Empty scene.** `TaskEnv.reset()` ends in `reload_envs()`, which parks the table
  off-screen and relocates stale rigid bodies. `EvalEnv.reset()` calls
  `layout_manager.set_saved_layout(...)` *before* the reset and
  `scene_manager.apply_saved_poses(...)` *after* it; the render script did neither, so
  `saved_layouts` stayed `None`, nothing was ever spawned, and the arms floated over an
  empty stage. `render_task_scene.py` now mirrors `EvalEnv.reset()`/`setup_scene()`. The
  script also dumps the prims under `/World/envs/env_0` after reset, which is the check
  that should have been run instead of inferring scene contents from pixels.
- **Tiled capture "stall".** `EvalEnv.get_obs_batch()` calls `self.render()` and *then*
  reads the annotators. The render script never called `render()`, so the annotators were
  never fed. With the render in place, all three task cameras return frames in
  milliseconds. There is no tiled-camera problem on this box.

The real hang has a different cause: **creating a standalone `isaaclab.sensors.Camera`
before the first `SimulationContext.reset()` makes that reset's render never return** once
the task scene is populated. Reproduced on `yam` and `arx_x5` simultaneously on separate
GPUs, >20 min each, stacks dumped in `simulation_context.render` → `_app.update()`. The
same standalone-camera trick works on `render_yam_demo.py`'s bare stage. The free-camera
option has been removed from `render_task_scene.py` — `cam_head` already frames the whole
workspace — so if you re-add one, expect this.

## What is verified

Without Isaac:

- YAM's URDF and the I2RT MuJoCo model are the same robot — FK agrees over 400 random
  configurations to a constant 9.486 mm base offset and a fixed 180° wrist rotation.
- Gripper direction, measured in MuJoCo: `joint7=joint8=0` → tip separation **101.1 mm**
  (open); `-0.04695` → **48.2 mm** (closed). Hence `gripper_scale: [-0.04695, 0.0]`, `sign: 1`.
- Reach: max tool reach **0.874 m**; the reachable table footprint covers the widest task
  workspace (`xlim [-0.45,0.45]`, `ylim [-0.25,0]`) with ~30 cm margin.
- Config resolution: `--env-cfg yam` selects `dual_yam` for every task, with **zero**
  behaviour change for `arx_x5` across all 37 tasks listed in `_task.yml`.
- Every name in `robot_config.yml` / `curobo_tmp.yml` exists in the URDF; the home pose is
  within joint limits; all meshes resolve.
- `doctor --env-cfg yam` passes, including the new eval-layout resolution check.

In Isaac, on `stack_bowls` (both arms, layout 0):

- **USD conversion works.** `convert_yam_usd.py` produces `Assets/Robots/yam/YAM.usd`
  (layered, with `configuration/YAM_*.usd`), carrying all 14 links and `joint1`-`joint8`.
  The `camera` link survives, as `merge_fixed_joints: False` intends.
- **The USD loads as an 8-DOF articulation** with joints in the expected order, so
  `arm_joint_indices` / `gripper_joint_indices` resolve correctly.
- **Arm gains are fine.** Max arm joint tracking error across a scripted trajectory is
  0.0069–0.0153 rad. No retune needed.
- **The gripper works** in both directions in a real task env (§4).
- **The full task scene builds and renders.** `env.reset()` 5.0 s; `apply_saved_poses()`
  0.3 s; `/World/envs/env_0` holds `robot0, robot1, Camera_0, Ground, Rooms, Table, rigid,
  geometry`; first `render()` 4.9 s (material compile), next nine 0.4 s total; 200-step
  settle 3.4 s.
- **All three task cameras produce real frames** through the eval path
  (`render()` → `capture_manager.step()`): `cam_head`, `cam_left_wrist`, `cam_right_wrist`,
  120 frames each.
- **cuRobo IK works.** Round-trip on each arm's own pose: `max|dq| = 0.0003 rad`, matching
  x5 exactly. Pre-grasp and descend IK over the bowls both solve.
- **The arms actually reach the objects.** Driving the IK solution puts the EE within
  **15–32 mm** of the commanded pre-grasp above a bowl, and the head camera shows both
  grippers over their bowls. (x5 on the same targets lands within 2.5–6.3 mm; YAM's
  larger residual is tracking lag over short segments, not an IK error — its IK reports
  0.00 mm.)
- **The wrist camera frames the grasp** (§8).

Across a multi-task sweep — `stack_bowls`, `stack_blocks`, `build_tower`, `organize_table`,
`push_T`, `hang_mugs`, `insert_key`, `pour_liquid_into_cup`, `fold_clothes` — every task
exits 0, builds its scene, renders all three cameras, and passes the IK round-trip on both
arms. `fold_clothes` is a garment task with no rigid objects, so it renders without a reach.

### Top-down reachability: YAM is not narrower than x5, but it rolls differently

Two sweep targets near the table centre-front solved for x5 and failed for YAM, so the
whole workspace was mapped rather than argued from two samples: IK over a
`x ∈ [-0.45, 0.45] × y ∈ [-0.25, 0.05]` grid at grasp height, for the left arm.

| embodiment | reachable at roll 0 | reachable given roll freedom |
| :-- | :-- | :-- |
| arx_x5 | 12/28 | 12/28 |
| yam | 9/28 | **14/28** |

So YAM's top-down footprint is *larger* than x5's; it simply needs a different wrist roll at
some positions, where x5 can hold roll 0 everywhere it reaches. A policy emitting full EE
poses is unaffected — but a scripted target that pins the roll will report false "IK
FAILED"s on YAM. `render_task_scene.py --reach` therefore retries a small set of rolls
(`GRASP_ROLLS_DEG`) before declaring a pose unreachable, which turned the `insert_key` and
`pour_liquid_into_cup` failures into 27–28 mm reaches.

What remains genuinely unreachable in the sweep is cross-body: an arm handed an object
~0.7 m away on the far side of the table. That fails identically for x5, so it is a limit of
the scripted target assignment, not of the embodiment.

Cosmetic: loading `YAM.usd` logs `Unresolved reference prim path
.../YAM_physics.usd</visuals/camera>` for each arm. The wrist camera still renders; x5 logs
analogous material-binding warnings.

## Still not verified

1. **No object has been picked up.** The arms reach a pre-grasp and close on a bowl, but no
   lift-and-place has been shown to succeed. cuRobo *planning* (`plan_path`, as opposed to
   IK) is still unexercised for YAM.
2. **Self-collision is off** (§4), so the arm can pass through itself, and `base` is now
   outside cuRobo's collision set (§6). Fine for bring-up, wrong for anything needing
   whole-arm collision realism. Both are fixed by authoring real collision geometry.
   Relatedly, `gen_yam_spheres.py` reports **coverage 0.021 for `link1`** — its sphere fit
   represents ~2% of the link. Harmless while self-collision is off and `link1` is ignored
   against `base`/`link2`, but it should be refit alongside real collision meshes.
3. **No policy eval has been run.** The eval path is still unexercised end to end because
   this box has no conda, which every `setup_eval_policy_server.sh` requires. Everything up
   to the policy boundary now works.
4. **Wrist-camera intrinsics are x5's D435, not a real D405** (§3) — the FOV is narrower
   than hardware.
5. **Appearance is invented, and textures do not render** (§9). The link colours are a
   guess at the real livery, and the `--texture-set` path binds its channels without
   producing a visible pattern.

## Driving a task without a policy

`scripts/internal/render_task_scene.py` builds the real `TaskEnv` and drives it directly,
mirroring `EvalEnv.reset()`/`setup_scene()` and the action path in
`EvalEnv.take_action_batch`. It is embodiment-generic — `--env-cfg arx_x5` gives the
baseline to A/B against, which is how §6 and §7 were separated from box-specific problems.

```bash
# gripper open/close in place, all task cameras
.venv/bin/python scripts/internal/render_task_scene.py --task stack_bowls --env-cfg yam

# cuRobo IK round-trip, then reach/descend/grasp/lift over a task object
.venv/bin/python scripts/internal/render_task_scene.py --task stack_bowls --env-cfg yam --reach
```

Useful flags:

- `--reach` — the check that matters for a new embodiment: it exercises the same
  `solve_ik` path `action_type == "ee"` uses, and reports **task-space** position error
  rather than just an IK status, so a wrong `delta_matrix` cannot pass silently. It pairs
  arms to objects by global nearest distance and retries several tool-axis rolls, so a
  reported failure is a real one.
- `--watchdog N` — dumps every thread's stack and aborts after N seconds in a phase. Isaac
  gives no output while blocked, so without this a hang and a slow frame look identical.
- `--heartbeat N` — timestamps the wait during long blocking calls.
- `--fast-render` — cheap render preset (no GI/reflections/AA). Used to tell an expensive
  first RTX frame from a hung one; it was not the cause of anything here.
- `--layout N` — which eval layout to load.

`app.close()` has been seen to hang for hours after a *successful* run on this box, so the
script ends with `os._exit(0)`. Still worth checking for stray `python ... render_*.py`
processes after a kill.

## Notes on the asset

The upstream I2RT URDF ships **visual geometry only — no `<collision>` elements**, so
`prepare_yam_urdf.py` mirrors visual→collision on the 9 structural links and leaves the
camera housing collision-free (matching x5). Output: `yam_robodojo.urdf`, which is what
both the USD and curobo use.

We use the D405 URDF variant: identical arm and gripper, but it carries a real `camera`
link, which is how x5 mounts `cam_wrist`.

Do **not** port the collision capsules from the I2RT MuJoCo model — they are expressed in
MuJoCo body frames that differ from the URDF link frames by that fixed 180° wrist rotation.
Planning would still "succeed" while clipping geometry.

`delta_matrix` is `[[0,0,1],[0,1,0],[-1,0,0]]`, not identity: x5's tool axis is `+x` of
`link6`, YAM's is `−z` of `gripper`. It is applied as
`endpose_rot = quat2mat(ee_quat) @ delta_matrix` (`robot_manager.py:214`), so its columns
are the RoboDojo EE axes expressed in the ee_link frame. §7 is the consequence of it being
non-identity.

### Dead end: `collider_type: convex_decomposition`

Tried, then reverted. The intuition was that the convex hull of `gripper.stl` (a U-shaped
palm the fingers travel inside) fills the slot and jams them. Reverted because the jam is a
self-collision problem (§4), and decomposition is not obviously cheaper or dearer here —
both collider types showed ~16 GB RSS in the task env. `convex_hull` is kept as the
conservative choice.

## Files

| Path | Role |
| :-- | :-- |
| `env_cfg/yam.yml` | env config; select with `--env-cfg yam`; `layout_config_name: arx_x5` |
| `env_cfg/robot/dual_yam.yml` | two arms at the `dual_x5` mounts |
| `env/robot_manager/robot_class/yam.py` | robot class (mirrors `x5.py`) |
| `env/robot_manager/robot_config/yam.py` | IsaacLab `ArticulationCfg` |
| `env/seed_manager/seed_manager.py` | `layout_config_name` support (§5) |
| `env/robot_manager/robot_manager.py` | `solve_ik` undoes `delta_matrix` (§7) |
| `Assets.local/Robots/yam/robot_config.yml` | joints, gripper, `delta_matrix`, camera |
| `Assets.local/Robots/yam/curobo_tmp.yml` | curobo template (`${ASSETS_PATH}`) |
| `scripts/internal/fetch_yam_assets.sh` | vendor the I2RT description |
| `scripts/internal/prepare_yam_urdf.py` | add collision geometry |
| `scripts/internal/convert_yam_usd.py` | URDF → USD |
| `scripts/internal/gen_yam_spheres.py` | curobo collision spheres |
| `scripts/internal/style_yam_usd.py` | surface materials on the imported USD |
| `scripts/internal/render_yam_demo.py` | scripted-trajectory sanity video (bare stage) |
| `scripts/internal/render_task_scene.py` | real task env + cameras + IK, any embodiment |
| `scripts/internal/verify_install.sh` | eval-layout resolution check (§5) |

#!/usr/bin/env python3
"""Give YAM.usd real surface materials, so the arm stops rendering as flat white.

Why this step exists
--------------------
IsaacLab's UrdfConverterCfg exposes no material options and the converter never touches
materials, so the Isaac URDF importer binds every visual mesh to a `DefaultMaterial` that
has *no surface shader and no inputs at all*. The renderer falls back to a default white
surface - which is why the imported arm looks like an untextured blockout.

The upstream I2RT URDF does carry a per-link <material> colour, but they are auto-assigned
CAD-export colours (purple base, orange link1, blue link2, ...) with no relation to the
real robot, and the importer drops them anyway.

This script authors an OmniPBR shader on each visual material - the same MDL x5's USD uses.
Run it after convert_yam_usd.py; conversion regenerates the USD and wipes these edits.

    .venv/bin/python scripts/internal/style_yam_usd.py --dry-run
    .venv/bin/python scripts/internal/style_yam_usd.py
    .venv/bin/python scripts/internal/style_yam_usd.py --preset two_tone
    .venv/bin/python scripts/internal/style_yam_usd.py --texture-set Assets/Material/material_0026

Textures work even though the meshes are STL with no UV coordinates, because OmniPBR's
`project_uvw` generates triplanar projection UVs at render time. Object space is used so
the pattern travels with the link instead of swimming as the arm moves.
"""
import argparse
import os
import pathlib
import sys
import traceback

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from _yam_paths import yam_dir  # noqa: E402

YAM = yam_dir()

# (diffuse rgb, roughness, metallic). Tune these against vendor photos of the real arm -
# they are a plausible industrial-arm look, not a measured match to I2RT's livery.
ANODIZED_DARK = ((0.055, 0.057, 0.062), 0.42, 0.35)
MACHINED_ALU = ((0.640, 0.650, 0.665), 0.32, 0.85)
PLASTIC_BLACK = ((0.035, 0.035, 0.038), 0.55, 0.0)
RUBBER_BLACK = ((0.022, 0.022, 0.024), 0.88, 0.0)
LENS_GLASS = ((0.020, 0.030, 0.045), 0.08, 0.20)

STRUCTURAL = ["base", "link1", "link2", "link3", "link4", "link5", "gripper"]

PRESETS = {
    # Uniform dark anodized body: reads as one machined part, hides that the meshes have
    # no surface detail of their own.
    "dark": {link: ANODIZED_DARK for link in STRUCTURAL},
    # Alternating housings/segments. More visual structure, and it makes joint motion far
    # easier to read in a render - which is the point during bring-up.
    "two_tone": {
        "base": ANODIZED_DARK,
        "link1": MACHINED_ALU,
        "link2": ANODIZED_DARK,
        "link3": MACHINED_ALU,
        "link4": ANODIZED_DARK,
        "link5": MACHINED_ALU,
        "gripper": ANODIZED_DARK,
    },
}

# Same for every preset: these are not structural links.
FIXED = {
    "tip_left": RUBBER_BLACK,
    "tip_right": RUBBER_BLACK,
    "camera_bracket": PLASTIC_BLACK,
    "camera_body": PLASTIC_BLACK,
    "camera_cover": PLASTIC_BLACK,
    "camera_cable_holder": PLASTIC_BLACK,
    "camera": LENS_GLASS,
}

ap = argparse.ArgumentParser()
ap.add_argument("--usd", default=str(YAM / "configuration" / "YAM_base.usd"),
                help="layer holding the visual materials (the converter's *_base.usd)")
ap.add_argument("--preset", choices=sorted(PRESETS), default="two_tone")
ap.add_argument("--texture-set", default=None,
                help="directory of a RoboDojo material (Assets/Material/material_XXXX) holding "
                     "*_BaseColor / *_Normal / *_ORM PNGs. Applied to the structural links via "
                     "triplanar projection, so no UVs are required.")
ap.add_argument("--texture-scale", type=float, default=6.0,
                help="repeats per metre for --texture-set; larger = finer pattern")
ap.add_argument("--keep-tint", action="store_true",
                help="keep the preset colour as a tint over the texture instead of letting "
                     "the texture supply the colour")
ap.add_argument("--dry-run", action="store_true", help="print the plan, write nothing")
args = ap.parse_args()

if args.texture_set and not pathlib.Path(args.texture_set).is_dir():
    raise SystemExit(f"--texture-set is not a directory: {args.texture_set}")

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

from isaaclab.app import AppLauncher  # noqa: E402

app = AppLauncher(headless=True).app

from pxr import Gf, Sdf, Usd, UsdShade  # noqa: E402

# OmniPBR channel -> filename suffix in a RoboDojo material directory.
TEXTURE_CHANNELS = {
    "diffuse_texture": "_BaseColor",
    "normalmap_texture": "_Normal",
    "ORM_texture": "_ORM",
}


def resolve_texture_set(directory):
    """Map OmniPBR texture inputs to the PNGs in a material directory."""
    found = {}
    files = sorted(pathlib.Path(directory).glob("*.png"))
    for channel, suffix in TEXTURE_CHANNELS.items():
        match = next((f for f in files if f.stem.endswith(suffix)), None)
        if match is not None:
            found[channel] = str(match.resolve())
    if "diffuse_texture" not in found:
        raise SystemExit(
            f"{directory} has no *_BaseColor png (found: {[f.name for f in files]})"
        )
    return found


TEXTURES = resolve_texture_set(args.texture_set) if args.texture_set else {}


def style_for(link: str):
    return FIXED.get(link) or PRESETS[args.preset].get(link)


def link_of(material_prim) -> str | None:
    """`/visuals/<link>/<mesh>/node_STL_BINARY_/Looks/DefaultMaterial` -> `<link>`."""
    parts = material_prim.GetPath().pathString.split("/")
    if len(parts) > 2 and parts[1] == "visuals":
        return parts[2]
    return None


def author(stage, material_prim, link: str) -> bool:
    style = style_for(link)
    if style is None:
        print(f"  {link:22s} no style entry, left as-is")
        return False
    color, roughness, metallic = style

    mat = UsdShade.Material(material_prim)
    shader = UsdShade.Shader.Define(stage, material_prim.GetPath().AppendChild("Shader"))
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")

    def put(name, type_name, value):
        shader.CreateInput(name, type_name).Set(value)

    put("diffuse_color_constant", Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*color))
    put("reflection_roughness_constant", Sdf.ValueTypeNames.Float, float(roughness))
    put("metallic_constant", Sdf.ValueTypeNames.Float, float(metallic))

    textured = TEXTURES and link in STRUCTURAL
    if textured:
        for channel, path in TEXTURES.items():
            put(channel, Sdf.ValueTypeNames.Asset, Sdf.AssetPath(path))
        if "ORM_texture" in TEXTURES:
            # Occlusion/Roughness/Metallic packed map; without this flag OmniPBR ignores it
            # and keeps the flat constants above.
            put("enable_ORM_texture", Sdf.ValueTypeNames.Bool, True)
        # STL carries no `st` primvar, so without projection the texture has no domain at
        # all. project_uvw generates triplanar UVs at render time.
        put("project_uvw", Sdf.ValueTypeNames.Bool, True)
        put("world_or_object", Sdf.ValueTypeNames.Bool, False)  # object space: moves with the link
        put("texture_scale", Sdf.ValueTypeNames.Float2,
            Gf.Vec2f(args.texture_scale, args.texture_scale))
        if args.keep_tint:
            put("diffuse_tint", Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*color))

    # MDL surfaces connect on the "mdl" render context, not the universal one.
    mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    print(f"  {link:22s} rgb={tuple(round(c, 3) for c in color)} "
          f"rough={roughness} metallic={metallic}{' +texture' if textured else ''}")
    return True


def main() -> None:
    usd_path = args.usd
    if not os.path.exists(usd_path):
        raise SystemExit(f"{usd_path} not found - run convert_yam_usd.py first.")

    stage = Usd.Stage.Open(usd_path, Usd.Stage.LoadAll)
    materials = [p for p in stage.TraverseAll() if p.IsA(UsdShade.Material) and link_of(p)]
    if not materials:
        raise SystemExit(
            f"No visual materials under /visuals in {usd_path}. The importer's layout may "
            f"have changed; re-inspect the stage before trusting this script."
        )

    print(f"[style] {usd_path}")
    print(f"[style] preset={args.preset} textures={list(TEXTURES) or 'none'} "
          f"({len(materials)} visual materials)")
    changed = 0
    for prim in materials:
        link = link_of(prim)
        if args.dry_run:
            style = style_for(link)
            print(f"  {link:22s} -> {style}")
            continue
        changed += author(stage, prim, link)

    if args.dry_run:
        print("[style] dry run, nothing written")
        return
    stage.GetRootLayer().Save()
    print(f"[style] styled {changed} materials and saved {usd_path}")
    print("[style] re-render to check: scripts/internal/render_task_scene.py "
          "--task stack_bowls --env-cfg yam")


try:
    main()
except BaseException:
    # app.close() hard-exits and would discard both the traceback and the exit code.
    traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(1)
else:
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)

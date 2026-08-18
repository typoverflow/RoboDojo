#!/usr/bin/env python3
"""Fit curobo collision spheres to the YAM collision meshes and emit curobo YAML.

The upstream I2RT URDF ships no collision geometry, so run prepare_yam_urdf.py first.
Spheres are fitted per link in that link's own frame (mesh transformed by the <collision>
origin), which is the frame curobo expects.

    .venv/bin/python scripts/internal/gen_yam_spheres.py

Prints a YAML block to paste into Assets/Robots/yam/curobo_tmp.yml under
robot_cfg.kinematics.collision_spheres (x5 stores its spheres inline the same way).
"""
import argparse
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import xml.etree.ElementTree as ET

from _yam_paths import yam_dir  # noqa: E402
import numpy as np
import trimesh

YAM = yam_dir()

# Bigger links get more spheres; the wrist and fingers need fidelity for grasping.
SPHERE_DENSITY = {
    "base": 0.6, "link1": 0.6, "link2": 1.0, "link3": 1.0,
    "link4": 0.8, "link5": 0.8, "gripper": 1.2, "tip_left": 1.0, "tip_right": 1.0,
}

# Links with a flat mounting face, reported on because a sphere that pokes through it can
# make the planner reject every configuration.
#
# `base` bolts to the table. MORPHIT approximates the flat-bottomed plate with a sphere
# whose bottom sits ~25 mm below the mounting face no matter the density - inherent to
# covering a box with spheres. CuroboPlanner models the table as a slab 25 mm below the
# mount, so that bulge just clips it, and a sphere on the *static* base is then in
# collision in every configuration: cuRobo rejected 100% of YAM IK queries. `base` is
# therefore excluded from collision_link_names in curobo_tmp.yml; this check exists so
# the next regeneration reports the protrusion instead of silently reintroducing it.
MOUNTING_FACE_AXIS = {"base": 2}  # link -> axis index whose mesh minimum is the face


def rpy_to_mat(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def link_meshes(urdf_path):
    root = ET.parse(urdf_path).getroot()
    out = {}
    for link in root.findall("link"):
        name = link.get("name")
        parts = []
        for col in link.findall("collision"):
            geom = col.find("geometry")
            mesh_el = geom.find("mesh") if geom is not None else None
            if mesh_el is None:
                continue
            mpath = urdf_path.parent / mesh_el.get("filename")
            m = trimesh.load_mesh(mpath, process=False)
            scale = mesh_el.get("scale")
            if scale:
                m.apply_scale([float(v) for v in scale.split()])
            o = col.find("origin")
            T = np.eye(4)
            if o is not None:
                T[:3, 3] = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
                T[:3, :3] = rpy_to_mat([float(v) for v in (o.get("rpy") or "0 0 0").split()])
            m.apply_transform(T)
            parts.append(m)
        if parts:
            out[name] = trimesh.util.concatenate(parts) if len(parts) > 1 else parts[0]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=str(YAM / "yam_robodojo.urdf"))
    ap.add_argument("--out", default=str(YAM / "collision_spheres.yml"))
    args = ap.parse_args()

    from curobo.sphere_fit import SphereFitType, fit_spheres_to_mesh

    meshes = link_meshes(pathlib.Path(args.urdf))
    print(f"links with collision meshes: {sorted(meshes)}")

    lines, total = ["    collision_spheres:"], 0
    for name in sorted(meshes):
        mesh = meshes[name]
        res = fit_spheres_to_mesh(
            mesh,
            sphere_density=SPHERE_DENSITY.get(name, 1.0),
            surface_radius=0.005,
            fit_type=SphereFitType.MORPHIT,
            compute_metrics=True,
        )
        centers = res.centers.detach().cpu().numpy()
        radii = res.radii.detach().cpu().numpy().reshape(-1)
        keep = radii > 1e-4
        centers, radii = centers[keep], radii[keep]

        axis = MOUNTING_FACE_AXIS.get(name)
        if axis is not None:
            face = float(mesh.bounds[0][axis])
            worst = float((face - (centers[:, axis] - radii)).max())
            if worst > 0:
                print(f"  {name:10s} NOTE: fit protrudes {worst * 1000:.1f} mm below the mounting "
                      f"face (axis {axis} = {face:+.4f}); keep this link out of "
                      f"collision_link_names or it collides with the table in every pose")

        total += len(radii)
        m = res.metrics
        print(f"  {name:10s} {len(radii):3d} spheres  "
              f"coverage={getattr(m,'coverage',float('nan')):.3f} "
              f"protrusion={getattr(m,'protrusion',float('nan')):.4f}")
        lines.append(f"      {name}:")
        for c, r in zip(centers, radii):
            lines.append("      - center:")
            for v in c:
                lines.append(f"        - {float(v)!r}")
            lines.append(f"        radius: {float(r)!r}")

    pathlib.Path(args.out).write_text("\n".join(lines) + "\n")
    print(f"\n{total} spheres -> {args.out}")
    print("Paste this block into Assets/Robots/yam/curobo_tmp.yml (replacing "
          "'collision_spheres: {}'), then re-run utils/update_embodiment_config_path.py")


if __name__ == "__main__":
    main()

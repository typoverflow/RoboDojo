#!/usr/bin/env python3
"""Derive a RoboDojo-ready YAM URDF from the upstream I2RT description.

The upstream i2rt YAM URDF ships <visual> geometry only - no <collision> elements at all.
Imported as-is, the robot would have no collision shapes in Isaac and curobo would have
nothing to fit spheres to. x5's URDF carries a collision mesh on every structural link and
none on its camera links; this mirrors that.

Writes yam_robodojo.urdf next to the source.
"""
import copy
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import xml.etree.ElementTree as ET

from _yam_paths import yam_dir  # noqa: E402

YAM = yam_dir()
SRC = YAM / "yam_linear_4310_d405.urdf"
DST = YAM / "yam_robodojo.urdf"

# Camera housing is cosmetic; giving it collision would trip self-collision against the
# wrist for no benefit (x5 leaves camera_base/camera collision-free for the same reason).
STRUCTURAL = {"base", "link1", "link2", "link3", "link4", "link5",
              "gripper", "tip_left", "tip_right"}


def main() -> None:
    tree = ET.parse(SRC)
    root = tree.getroot()

    added = []
    for link in root.findall("link"):
        name = link.get("name")
        if name not in STRUCTURAL:
            continue
        if link.findall("collision"):
            continue
        visuals = link.findall("visual")
        if not visuals:
            continue
        for vis in visuals:
            col = ET.SubElement(link, "collision")
            for tag in ("origin", "geometry"):
                el = vis.find(tag)
                if el is not None:
                    col.append(copy.deepcopy(el))
        added.append(name)

    ET.indent(tree, space="  ")
    tree.write(DST, encoding="utf-8", xml_declaration=True)

    print(f"source : {SRC.name}")
    print(f"wrote  : {DST.name}")
    print(f"added collision to {len(added)} links: {', '.join(added)}")
    skipped = [link.get("name") for link in root.findall("link")
               if link.get("name") not in STRUCTURAL]
    print(f"left collision-free (cosmetic): {', '.join(skipped)}")


if __name__ == "__main__":
    main()

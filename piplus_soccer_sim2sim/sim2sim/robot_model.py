# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Helpers for selecting the PiPlus MuJoCo robot and soccer scene assets."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

ROBOT_VARIANTS = ("PiPlus_S_12L8A0G2H0W", "piplus_h0w")
_ROBOT_VARIANT_ALIASES = {
    "PiPlus_S_12L8A0G2H0W": "PiPlus_S_12L8A0G2H0W",
    "piplus_h0w": "PiPlus_S_12L8A0G2H0W",
}

SCENE_TO_XML = {
    "flat": "parkour_scene.xml",
    "stairs": "parkour_stairs_scene.xml",
    "2layerstairs": "parkour_2layerstairs_scene.xml",
    "competition_v1": "parkour_competition_v1_scene.xml",
    "cliff_jump": "parkour_cliff_jump_scene.xml",
    "stair2layers": "stair2layers.xml",
    "wuyan": "parkour_wuyan_scene.xml",
}

_PACKAGE_ROOT = Path(__file__).resolve().parents[1]
_SCENE_XML_DIR = _PACKAGE_ROOT / "assets" / "unitree_g1" / "xml"
_GENERATED_XML_DIR = Path(__file__).resolve().parent / "_generated_xml"
_PIPLUS_SOURCE_XML = _PACKAGE_ROOT / "assets" / "PiPlus_S_12L8A0G2H0W" / "xml" / "mjmodel.xml"


def resolve_scene_xml(scene: str, xml_path: str | None, robot_variant: str) -> str:
    """Resolve the final MuJoCo scene XML used by transfer."""
    if xml_path is not None:
        return xml_path

    if scene not in SCENE_TO_XML:
        raise ValueError(f"Unknown scene '{scene}'. Available: {list(SCENE_TO_XML.keys())}")

    base_scene_path = _SCENE_XML_DIR / SCENE_TO_XML[scene]
    robot_xml_path = resolve_robot_xml(robot_variant)
    return _compose_scene_xml(
        base_scene_path=base_scene_path,
        robot_xml_path=robot_xml_path,
        robot_variant=_canonicalize_robot_variant(robot_variant),
    )


def resolve_robot_xml(robot_variant: str) -> str:
    """Resolve or generate the PiPlus robot-only MJCF used by parkour scenes."""
    canonical_variant = _canonicalize_robot_variant(robot_variant)
    source_xml_path = _resolve_piplus_source_xml()
    target_path = _GENERATED_XML_DIR / f"{canonical_variant}_robot_only.xml"
    if _needs_regeneration(target_path, source_xml_path, Path(__file__).resolve()):
        _generate_piplus_robot_xml(target_path=target_path, source_xml_path=source_xml_path)
    return str(target_path)


def _canonicalize_robot_variant(robot_variant: str) -> str:
    if robot_variant not in _ROBOT_VARIANT_ALIASES:
        raise ValueError(f"Unknown robot_variant '{robot_variant}'. Available: {list(ROBOT_VARIANTS)}")
    return _ROBOT_VARIANT_ALIASES[robot_variant]


def _resolve_piplus_source_xml() -> Path:
    candidates = [_PIPLUS_SOURCE_XML]

    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise FileNotFoundError(
        "Unable to locate PiPlus MJCF. Tried:\n" + "\n".join(str(candidate) for candidate in candidates)
    )


def _needs_regeneration(target_path: Path, *source_paths: Path) -> bool:
    if not target_path.exists():
        return True
    target_mtime = target_path.stat().st_mtime
    return any(source_path.stat().st_mtime > target_mtime for source_path in source_paths)


def _generate_piplus_robot_xml(target_path: Path, source_xml_path: Path) -> None:
    tree = ET.parse(source_xml_path)
    root = tree.getroot()
    root.set("model", "PiPlus_S_12L8A0G2H0W_robot_only")

    compiler = _require(root.find("./compiler"), "compiler")
    meshdir = compiler.get("meshdir")
    if meshdir:
        compiler.set("meshdir", str((source_xml_path.parent / meshdir).resolve()))

    # Reserve geom group 0 for terrain so the depth renderer can raycast only
    # against the environment, not the robot itself.
    for geom in root.findall(".//worldbody//geom"):
        geom.set("group", "1")

    _ensure_root_freejoint(root)

    for tag_name in ("asset", "worldbody"):
        elements = root.findall(f"./{tag_name}")
        for element in elements[1:]:
            root.remove(element)

    for tag_name in ("statistic", "visual"):
        for element in root.findall(f"./{tag_name}"):
            root.remove(element)

    target_path.parent.mkdir(parents=True, exist_ok=True)
    if hasattr(ET, "indent"):
        ET.indent(tree, space="  ")
    tree.write(target_path, encoding="utf-8", xml_declaration=False)


def _ensure_root_freejoint(root: ET.Element) -> None:
    if root.find(".//freejoint") is not None:
        return
    root_body = root.find("./worldbody/body")
    if root_body is None:
        raise ValueError("PiPlus model has no root body to attach a freejoint.")
    root_body.insert(0, ET.Element("freejoint", {"name": "root_joint"}))


def _compose_scene_xml(base_scene_path: Path, robot_xml_path: str, robot_variant: str) -> str:
    composed_scene_path = _SCENE_XML_DIR / f"{base_scene_path.stem}_{robot_variant}.xml"
    robot_xml = Path(robot_xml_path)
    if _needs_regeneration(composed_scene_path, base_scene_path, robot_xml, Path(__file__).resolve()):
        tree = ET.parse(base_scene_path)
        root = tree.getroot()
        include = _require(root.find("./include"), f"scene-include:{base_scene_path.name}")
        include.set("file", str(robot_xml))
        if hasattr(ET, "indent"):
            ET.indent(tree, space="  ")
        tree.write(composed_scene_path, encoding="utf-8", xml_declaration=False)
    return str(composed_scene_path)


def _require(element: ET.Element | None, name: str) -> ET.Element:
    if element is None:
        raise ValueError(f"Failed to locate XML element: {name}")
    return element

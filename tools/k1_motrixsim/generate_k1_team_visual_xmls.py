#!/usr/bin/env python3
"""Generate K1 MJCF files with old physics and team-specific URDF visuals."""

from __future__ import annotations

import re
import struct
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
K1_DIR = REPO_ROOT / "simulation/motrixsim/assets/robots/k1"
OLD_XML = K1_DIR / "K1_22dof.xml"
MUJOCO_MESHDIR = K1_DIR / "meshes"

TEAM_INPUTS = {
    "red": K1_DIR / "K1_urdf-r/K1/K1.urdf",
    "blue": K1_DIR / "K1_urdf-b/K1/K1.urdf",
}
TEAM_OUTPUTS = {
    "red": K1_DIR / "K1_22dof_red_visual.xml",
    "blue": K1_DIR / "K1_22dof_blue_visual.xml",
}
BINARY_STL_CACHE = K1_DIR / "generated_visuals_binary"


def parse_xyz(value: str | None) -> str | None:
    if not value:
        return None
    vals = [float(v) for v in value.split()]
    if all(abs(v) < 1e-12 for v in vals):
        return None
    return " ".join(f"{v:.9g}" for v in vals)


def sanitize_name(value: str) -> str:
    return re.sub(r"[^A-Za-z0-9_]+", "_", value).strip("_")


def is_ascii_stl(path: Path) -> bool:
    head = path.read_bytes()[:512]
    if not head.lstrip().startswith(b"solid"):
        return False
    return b"facet" in head or b"\n" in head


def convert_ascii_stl_to_binary(src: Path, dst: Path) -> Path:
    dst.parent.mkdir(parents=True, exist_ok=True)
    triangles: list[tuple[tuple[float, float, float], list[tuple[float, float, float]]]] = []
    normal: tuple[float, float, float] = (0.0, 0.0, 0.0)
    vertices: list[tuple[float, float, float]] = []
    for raw in src.read_text(errors="replace").splitlines():
        parts = raw.strip().split()
        if not parts:
            continue
        if parts[:2] == ["facet", "normal"] and len(parts) >= 5:
            normal = (float(parts[2]), float(parts[3]), float(parts[4]))
            vertices = []
        elif parts[0] == "vertex" and len(parts) >= 4:
            vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
            if len(vertices) == 3:
                triangles.append((normal, vertices))
                vertices = []
    with dst.open("wb") as f:
        header = f"converted from ASCII STL: {src.name}".encode("ascii", errors="ignore")[:80]
        f.write(header.ljust(80, b"\0"))
        f.write(struct.pack("<I", len(triangles)))
        for normal, verts in triangles:
            f.write(struct.pack("<3f", *normal))
            for vertex in verts:
                f.write(struct.pack("<3f", *vertex))
            f.write(struct.pack("<H", 0))
    return dst


def mesh_path_for_mujoco(mesh_path: Path, urdf_dir: Path, team: str) -> Path:
    if not is_ascii_stl(mesh_path):
        return mesh_path
    rel = mesh_path.relative_to(urdf_dir)
    dst = BINARY_STL_CACHE / team / rel
    return convert_ascii_stl_to_binary(mesh_path, dst)


def mesh_file_attr(mesh_path: Path) -> str:
    return Path("../").joinpath(mesh_path.relative_to(K1_DIR)).as_posix()


def is_old_visual_geom(geom: ET.Element) -> bool:
    return (
        geom.tag == "geom"
        and geom.get("type") == "mesh"
        and geom.get("contype") in ("0", "0.0")
        and geom.get("conaffinity") in ("0", "0.0")
        and geom.get("group") == "1"
        and geom.get("density") in ("0", "0.0")
    )


def remove_old_visual_geoms(root: ET.Element) -> int:
    removed = 0
    for body in root.findall(".//body"):
        for child in list(body):
            if is_old_visual_geom(child):
                body.remove(child)
                removed += 1
    return removed


def hide_nonvisual_collision_geoms(root: ET.Element) -> int:
    hidden = 0
    for body in root.findall(".//body"):
        for geom in body.findall("geom"):
            if is_old_visual_geom(geom):
                continue
            rgba = geom.get("rgba", "1 1 1 1").split()
            if len(rgba) == 4 and float(rgba[3]) == 0.0:
                continue
            if len(rgba) != 4:
                rgba = ["1", "1", "1", "1"]
            rgba[3] = "0"
            geom.set("rgba", " ".join(rgba))
            hidden += 1
    return hidden


def color_for_visual(visual: ET.Element, material_colors: dict[str, str]) -> str | None:
    material = visual.find("material")
    if material is None:
        return None
    color = material.find("color")
    if color is not None and color.get("rgba"):
        return color.get("rgba")
    name = material.get("name")
    if name:
        return material_colors.get(name)
    return None


def collect_urdf_material_colors(urdf_root: ET.Element) -> dict[str, str]:
    colors = {}
    for material in urdf_root.findall("material"):
        name = material.get("name")
        color = material.find("color")
        if name and color is not None and color.get("rgba"):
            colors[name] = color.get("rgba", "")
    return colors


def collect_body_map(root: ET.Element) -> dict[str, ET.Element]:
    return {body.get("name", ""): body for body in root.findall(".//body") if body.get("name")}


def ensure_asset(root: ET.Element) -> ET.Element:
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    return asset


def add_urdf_visuals(root: ET.Element, urdf_path: Path, team: str) -> tuple[int, int]:
    urdf_root = ET.parse(urdf_path).getroot()
    material_colors = collect_urdf_material_colors(urdf_root)
    body_map = collect_body_map(root)
    asset = ensure_asset(root)

    added = 0
    skipped = 0
    used_asset_names: set[str] = {mesh.get("name", "") for mesh in asset.findall("mesh") if mesh.get("name")}

    for link in urdf_root.findall("link"):
        link_name = link.get("name")
        if not link_name or link_name not in body_map:
            skipped += len(link.findall("visual"))
            continue
        body = body_map[link_name]
        for index, visual in enumerate(link.findall("visual")):
            mesh = visual.find("./geometry/mesh")
            filename = mesh.get("filename") if mesh is not None else None
            if not filename:
                skipped += 1
                continue
            mesh_path = (urdf_path.parent / filename).resolve()
            if not mesh_path.is_file():
                raise FileNotFoundError(f"Missing mesh referenced by {urdf_path}: {filename}")
            mesh_path = mesh_path_for_mujoco(mesh_path, urdf_path.parent, team).resolve()

            raw_visual_name = visual.get("name") or f"{link_name}_{index}_{Path(filename).stem}"
            asset_name = sanitize_name(f"{team}__{link_name}__{raw_visual_name}")
            base_asset_name = asset_name
            suffix = 1
            while asset_name in used_asset_names:
                suffix += 1
                asset_name = f"{base_asset_name}_{suffix}"
            used_asset_names.add(asset_name)

            ET.SubElement(asset, "mesh", name=asset_name, file=mesh_file_attr(mesh_path))

            geom_attrs = {
                "type": "mesh",
                "contype": "0",
                "conaffinity": "0",
                "group": "1",
                "density": "0",
                "mesh": asset_name,
            }
            origin = visual.find("origin")
            if origin is not None:
                pos = parse_xyz(origin.get("xyz"))
                euler = parse_xyz(origin.get("rpy"))
                if pos:
                    geom_attrs["pos"] = pos
                if euler:
                    geom_attrs["euler"] = euler
            rgba = color_for_visual(visual, material_colors)
            if rgba:
                geom_attrs["rgba"] = rgba
            body.insert(0, ET.Element("geom", geom_attrs))
            added += 1

    return added, skipped


def generate_for_team(team: str, urdf_path: Path, out_path: Path) -> None:
    root = ET.parse(OLD_XML).getroot()
    removed = remove_old_visual_geoms(root)
    hidden = hide_nonvisual_collision_geoms(root)
    added, skipped = add_urdf_visuals(root, urdf_path, team)
    ET.indent(root, space="  ")
    out_path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    print(f"{team}: wrote {out_path.relative_to(REPO_ROOT)}")
    print(f"  removed old visual geoms: {removed}")
    print(f"  hidden collision/nonvisual geoms: {hidden}")
    print(f"  added URDF visual geoms: {added}")
    print(f"  skipped URDF visuals: {skipped}")


def main() -> int:
    for team, urdf_path in TEAM_INPUTS.items():
        generate_for_team(team, urdf_path, TEAM_OUTPUTS[team])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

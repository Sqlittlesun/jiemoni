from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Dict

import yaml

from mos_adapter.compat.ros_shim import set_param


def _flatten(prefix: str, value: Any, out: Dict[str, Any]) -> None:
    if isinstance(value, dict):
        for key, child in value.items():
            _flatten(f"{prefix}/{key}", child, out)
    else:
        out[prefix] = value


def _set_nested_params(prefix: str, value: Any) -> None:
    set_param(prefix, value)
    if isinstance(value, dict):
        for key, child in value.items():
            _set_nested_params(f"{prefix}/{key}", child)


def load_yaml_params(path: str | Path, private: bool = False) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    flat: Dict[str, Any] = {}
    for key, value in data.items():
        root = f"~{key}" if private else f"/{key}"
        _set_nested_params(root, value)
        _flatten(root, value, flat)
    for key, value in flat.items():
        set_param(key, value)
    return flat


def load_mos_dbehavior_params(
    mos_dbehavior_root: str | Path,
    robot_id: int,
    role: str = "GCDynamic",
    attack_right: bool = True,
    simulation: bool = True,
    team_number: int = 12,
) -> None:
    root = Path(mos_dbehavior_root)
    config_dir = root / "config"
    for name in ("constant.yml", "debug.yml", "move.yml", "role.yml"):
        load_yaml_params(config_dir / name, private=False)
        load_yaml_params(config_dir / name, private=True)
    with open(config_dir / "role.yml", "r", encoding="utf-8") as f:
        role_config = yaml.safe_load(f) or {}
    fixed_id_map = (
        role_config.get("dbehavior", {})
        .get("dynamic_role", {})
        .get("fixed_id_map", {})
    )
    set_param("/dbehavior/dynamic_role/fixed_id_map", fixed_id_map)
    set_param("~dbehavior/dynamic_role/fixed_id_map", fixed_id_map)

    set_param("~RobotId", int(robot_id))
    set_param("~role", role)
    set_param("/ZJUDancer/Role", role)
    set_param("/ZJUDancer/AttackRight", bool(attack_right))
    set_param("/ZJUDancer/AlongGrass", True)
    set_param("/ZJUDancer/Simulation", bool(simulation))
    set_param("/ZJUDancer/TeamNumber", int(team_number))
    os.environ["ZJUDANCER_ROBOTID"] = str(robot_id)
    os.environ["ZJUDANCER_ROLE"] = role
    os.environ["ZJUDANCER_TEAM_NUMBER"] = str(team_number)
    os.environ["ZJUDANCER_ATTACK_RIGHT"] = "1" if attack_right else "0"
    os.environ["ZJUDANCER_SIMULATION"] = "1" if simulation else "0"

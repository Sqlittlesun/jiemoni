# Copyright (c) 2024, Project Instinct
# SPDX-License-Identifier: BSD-3-Clause

"""Compose a flat soccer scene (floor + ball) that ``<include>``-s the PiPlus
robot-only MJCF.

The robot-only XML already has its geoms on group 1; the floor and ball go on
group 0. The ball is a free body (sphere, radius 0.11 m, mass 0.45 kg) matching
the training ``RigidObjectCfg``.

IMPORTANT body/joint ordering: the ``<include>`` is emitted *before* the scene
worldbody so the robot's free joint is DOF 0 (qpos[0:7]); the ball's free joint
is appended last. The MuJoCoSim resolves the ball joint by name, so the exact
index does not matter, but keeping the robot root first keeps qpos[0:7] valid
for the base pose.
"""

from __future__ import annotations

from pathlib import Path


_SCENE_TEMPLATE = """<mujoco model="piplus_soccer_scene">
  <include file="{robot_xml}" />
  <statistic center="0.5 0.0 0.4" extent="3.0" />
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0" />
    <rgba haze="0.15 0.25 0.35 1" />
    <global azimuth="-130" elevation="-20" offwidth="1920" offheight="1080" />
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072" />
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.15 0.45 0.2" rgb2="0.1 0.35 0.15" markrgb="0.9 0.9 0.9" width="300" height="300" />
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.1" />
    <material name="ball_mat" rgba="1.0 0.55 0.0 1.0" />
  </asset>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" directional="true" />
    <geom name="floor" type="plane" size="0 0 0.05" material="groundplane"
          friction="{floor_friction}" group="0" condim="3" />
    <body name="ball" pos="{ball_x} {ball_y} {ball_z}">
      <freejoint name="ball_free" />
      <geom name="ball_geom" type="sphere" size="{ball_radius}" mass="{ball_mass}"
            material="ball_mat" group="0" condim="6" priority="1"
            friction="{ball_friction}" solref="{ball_solref}" solimp="0.9 0.95 0.001" />
    </body>
  </worldbody>
</mujoco>
"""


def compose_soccer_scene(
    robot_xml_path: str,
    out_path: str,
    ball_spawn: tuple[float, float, float] = (0.5, 0.0, 0.11),
    ball_radius: float = 0.11,
    ball_mass: float = 0.45,
    ball_restitution: float = 0.6,
    floor_friction: tuple[float, float, float] = (1.0, 0.005, 0.0001),
    ball_friction: tuple[float, float, float] = (0.6, 0.01, 0.0001),
) -> str:
    """Write a composed soccer scene XML and return its path.

    Args:
        robot_xml_path: absolute path to the PiPlus robot-only MJCF.
        out_path: where to write the composed scene.
        ball_spawn: initial ball (x, y, z) in world frame.
        ball_radius / ball_mass: ball geometry / inertia (training defaults).
        ball_restitution: bounciness, encoded via MuJoCo ``solref`` damping.
        floor_friction / ball_friction: MuJoCo friction triplets.
    """
    robot_xml_path = str(Path(robot_xml_path).resolve())
    # Map restitution roughly onto solref: damping ratio < 1 -> bouncier.
    # solref = [timeconst, dampratio]; lower dampratio bounces more.
    dampratio = max(0.05, min(1.0, 1.0 - float(ball_restitution)))
    ball_solref = f"0.02 {dampratio:.3f}"

    text = _SCENE_TEMPLATE.format(
        robot_xml=robot_xml_path,
        floor_friction=" ".join(str(v) for v in floor_friction),
        ball_x=ball_spawn[0],
        ball_y=ball_spawn[1],
        ball_z=ball_spawn[2],
        ball_radius=ball_radius,
        ball_mass=ball_mass,
        ball_friction=" ".join(str(v) for v in ball_friction),
        ball_solref=ball_solref,
    )

    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(text, encoding="utf-8")
    return str(out_path)
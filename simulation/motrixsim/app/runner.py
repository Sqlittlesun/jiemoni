#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

from __future__ import annotations

import os
import sys
from pathlib import Path

# Prefer headless-capable GL backend for web streaming.
# Linux servers without DISPLAY use egl; Windows must use wgl (egl/osmesa
# are unavailable there). Correct a stale/invalid backend if one is set.
if sys.platform.startswith("win"):
    if os.environ.get("MUJOCO_GL", "").lower() in ("", "egl", "osmesa", "glx"):
        os.environ["MUJOCO_GL"] = "wgl"
else:
    os.environ.setdefault("MUJOCO_GL", "egl")

from .multi_robot_sim import run_sim
from .runtime_config import parse_runtime_args

MUJOCO_DIR = Path(__file__).resolve().parents[1]


def main():
    args = parse_runtime_args(MUJOCO_DIR)
    template_dir = MUJOCO_DIR / "web" / "templates"
    run_sim(args=args, template_dir=template_dir)


if __name__ == "__main__":
    main()

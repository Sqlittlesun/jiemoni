#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

from __future__ import annotations

import os
import subprocess
from pathlib import Path

from .multi_robot_sim import run_sim
from .runtime_config import parse_runtime_args

MUJOCO_DIR = Path(__file__).resolve().parents[1]


def _vulkan_icd_available(path: Path) -> bool:
    """Check that an ICD can enumerate a physical Vulkan device before forcing it."""
    env = dict(os.environ)
    env["VK_ICD_FILENAMES"] = str(path)
    env.setdefault("XDG_RUNTIME_DIR", "/tmp/xdg")
    try:
        proc = subprocess.run(
            ["vulkaninfo", "--summary"],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=3.0,
            check=False,
        )
    except (FileNotFoundError, subprocess.SubprocessError):
        return False
    return proc.returncode == 0


def _configure_render_env() -> None:
    """Prefer hardware/virtio Vulkan over Mesa llvmpipe for Motrix RenderApp."""
    os.environ.setdefault("RUST_LOG", "error,bevy_render::view::window::screenshot=off")
    os.environ.setdefault("WGPU_BACKEND", "vulkan")
    os.environ.setdefault("XDG_RUNTIME_DIR", "/tmp/xdg")
    Path(os.environ["XDG_RUNTIME_DIR"]).mkdir(parents=True, exist_ok=True)

    if os.environ.get("VK_ICD_FILENAMES"):
        print(f"[MotrixRenderEnv] VK_ICD_FILENAMES preset: {os.environ['VK_ICD_FILENAMES']}")
        return

    preferred = (
        Path("/etc/vulkan/icd.d/nvidia_icd.json"),
        Path("/usr/share/vulkan/icd.d/virtio_icd.x86_64.json"),
        Path("/usr/share/vulkan/icd.d/radeon_icd.x86_64.json"),
        Path("/usr/share/vulkan/icd.d/intel_icd.x86_64.json"),
        Path("/usr/share/vulkan/icd.d/intel_hasvk_icd.x86_64.json"),
    )
    for path in preferred:
        if path.exists() and _vulkan_icd_available(path):
            os.environ["VK_ICD_FILENAMES"] = str(path)
            print(f"[MotrixRenderEnv] VK_ICD_FILENAMES={path}")
            return

    print("[MotrixRenderEnv] No usable non-llvmpipe Vulkan ICD found; renderer may use llvmpipe")


def main():
    _configure_render_env()
    args = parse_runtime_args(MUJOCO_DIR)
    template_dir = MUJOCO_DIR / "web" / "templates"
    run_sim(args=args, template_dir=template_dir)


if __name__ == "__main__":
    main()

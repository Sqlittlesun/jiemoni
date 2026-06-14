from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


@dataclass
class CommandResponseConfig:
    yaw_deadband: float = 0.0
    yaw_gain: float = 1.0
    yaw_max: float | None = None


class CommandResponseModel:
    """Sim-only command shaping to approximate real robot velocity dead zones."""

    def __init__(self, config: CommandResponseConfig | None = None) -> None:
        self.config = config or CommandResponseConfig()

    def apply(self, cmd_vel: Sequence[float]) -> Tuple[float, float, float]:
        if len(cmd_vel) < 3:
            return (0.0, 0.0, 0.0)
        vx = float(cmd_vel[0])
        vy = float(cmd_vel[1])
        wz = self._shape_yaw(float(cmd_vel[2]))
        return (vx, vy, wz)

    def _shape_yaw(self, wz: float) -> float:
        cfg = self.config
        deadband = max(0.0, float(cfg.yaw_deadband))
        if abs(wz) < deadband:
            print(f"DEADBAND: {wz} / {deadband}")
            return 0.0
        # \TODO:    静摩擦和动摩擦
        # if wz > 0:
        #     wz -= deadband / 2
        # else:
        #     wz += deadband / 2
        shaped = float(cfg.yaw_gain) * wz
        if cfg.yaw_max is not None and math.isfinite(float(cfg.yaw_max)):
            limit = abs(float(cfg.yaw_max))
            shaped = _clamp(shaped, -limit, limit)
        print(f"SHAPED: {shaped}")
        return shaped

from __future__ import annotations

from typing import Sequence

from mos_adapter.compat.messages import HeadCommand, MotionInfo


class SimMotionFeedback:
    """Minimal dancer-io feedback model for ROS-free simulation."""

    def __init__(self, instant_head: bool = True, walk_epsilon: float = 1e-4) -> None:
        self.instant_head = instant_head
        self.walk_epsilon = walk_epsilon
        self._head = HeadCommand()
        self._cmd_vel = (0.0, 0.0, 0.0)

    def apply(self, motion: MotionInfo) -> MotionInfo:
        motion.curPlat = HeadCommand(
            pitch=self._head.pitch,
            yaw=self._head.yaw,
            pitchSpeed=self._head.pitchSpeed,
            yawSpeed=self._head.yawSpeed,
        )
        if any(abs(v) > self.walk_epsilon for v in self._cmd_vel):
            motion.status = MotionInfo.WALKING
        else:
            motion.status = MotionInfo.STANDBY
        motion.stable = True
        motion.lower_board_connected = True
        return motion

    def observe_head_command(self, head_cmd: HeadCommand | None) -> None:
        if head_cmd is None:
            return
        if self.instant_head:
            self._head = HeadCommand(
                pitch=head_cmd.pitch,
                yaw=head_cmd.yaw,
                pitchSpeed=head_cmd.pitchSpeed,
                yawSpeed=head_cmd.yawSpeed,
            )

    def observe_cmd_vel(self, cmd_vel: Sequence[float]) -> None:
        if len(cmd_vel) < 3:
            self._cmd_vel = (0.0, 0.0, 0.0)
            return
        self._cmd_vel = (float(cmd_vel[0]), float(cmd_vel[1]), float(cmd_vel[2]))

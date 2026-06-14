from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from mos_adapter.compat.messages import ActionCommand, BodyCommand, Joy, PlannerInfo, Vector3, VisionInfo


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _adjust_rad(angle: float) -> float:
    """将角度规整到 [-pi, pi) 区间。"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


@dataclass
class MotionCommConfig:
    """运动控制器的全部可调参数。

    保留 legacy 接口的全部字段，同时新增反振荡运球控制器所需的参数。
    """

    # =========================================================================
    # 通用速度生成参数（与 legacy 接口对齐）
    # =========================================================================
    vel_gen_deadband: float = 0.14          # 线速度死区 (m)
    vel_gen_deadband_yaw: float = 0.20      # 角速度死区 (rad)
    vel_gen_kp: float = 0.5                 # 线速度 P 增益
    vel_gen_kp_yaw: float = 0.57            # 角速度 P 增益
    vel_gen_vx_min: float = 0.4             # 最小前向速度 (m/s)
    vel_gen_vx_max: float = 1.5             # 最大前向速度 (m/s)
    vel_gen_vy_min: float = 0.4             # 最小侧向速度 (m/s)
    vel_gen_vy_max: float = 1.0             # 最大侧向速度 (m/s)
    vel_gen_wz_min: float = 0.75            # 最小角速度 (rad/s)
    vel_gen_wz_max: float = 1.0             # 最大角速度 (rad/s)

    # =========================================================================
    # 运球状态机阈值（反振荡设计的核心）
    # =========================================================================

    # --- RECOVER 阶段：球在身后时触发 ---
    dribble_recover_bx_min: float = -0.02   # bx 低于此值视为"球在身后"，需要后退

    # --- APPROACH 阶段：球在前方但距离较远 ---
    # 进入/退出迟滞：防止球距在 0.55 附近时 APPROACH↔SETTLE 反复跳变
    dribble_approach_enter_dist: float = 0.58   # 球距超过此值进入 APPROACH（紧）
    dribble_approach_exit_dist: float = 0.52    # 球距低于此值退出 APPROACH（松）

    # --- PUSH 窗口：球需要在这个窗口内才能推 ---
    dribble_target_bx: float = 0.24         # 理想推球时球在机器人前方的距离 (m)
    # 进入 PUSH 的紧窗口（球必须位置很好才允许推）
    dribble_push_enter_bx_tol: float = 0.10
    dribble_push_enter_by_tol: float = 0.07
    # 退出 PUSH 的松窗口（已经在推时，球漂移多一些也不会退出）
    dribble_push_exit_bx_tol: float = 0.16
    dribble_push_exit_by_tol: float = 0.14

    # =========================================================================
    # 运球各阶段增益（故意取低值，保证过阻尼）
    # =========================================================================

    # APPROACH 阶段增益 — 粗调，较大增益快速逼近
    dribble_approach_vx_kp: float = 0.65
    dribble_approach_vy_kp: float = 0.70
    dribble_approach_wz_kp: float = 0.60

    # SETTLE 阶段增益 — 微调，比 APPROACH 更低
    dribble_settle_vx_kp: float = 0.40
    dribble_settle_vy_kp: float = 0.55
    dribble_settle_wz_kp: float = 0.28

    # PUSH 阶段修正增益 — 极小，前馈主导
    dribble_push_lateral_kp: float = 0.35    # 推球时侧向修正
    dribble_push_ball_wz_kp: float = 0.30    # 推球时对球偏移的旋转修正
    dribble_push_goal_wz_kp: float = 0.25    # 推球时对目标方向的旋转修正

    # RECOVER 阶段增益
    dribble_recover_vx_kp: float = 0.35
    dribble_recover_vy_kp: float = 0.55
    dribble_recover_wz_kp: float = 0.35

    # =========================================================================
    # 运球速度限制
    # =========================================================================
    dribble_approach_vx_max: float = 0.58
    dribble_approach_vy_max: float = 0.32
    dribble_approach_wz_max: float = 0.35
    dribble_settle_vx_max: float = 0.20
    dribble_settle_vy_max: float = 0.16
    dribble_settle_wz_max: float = 0.18
    dribble_recover_vx_max: float = 0.18
    dribble_recover_vy_max: float = 0.13
    dribble_recover_wz_max: float = 0.18

    # PUSH 阶段前馈速度范围
    dribble_push_vx_min: float = 0.52        # power=0 时的推球速度
    dribble_push_vx_max: float = 0.78        # power=1 时的推球速度
    dribble_push_vy_max: float = 0.08        # 推球时最大侧向修正
    dribble_push_wz_max: float = 0.22        # 推球时最大旋转修正

    # =========================================================================
    # 命令平滑（slew rate limiting）
    # =========================================================================
    cmd_slew_vx: float = 0.70   # vx 每步最大变化量
    cmd_slew_vy: float = 0.08   # vy 每步最大变化量
    cmd_slew_wz: float = 0.08   # wz 每步最大变化量

    # =========================================================================
    # 杂项（与 legacy 接口对齐）
    # =========================================================================
    gait1_distance_stop: float = 0.14
    gait1_yaw_deadband: float = 0.2
    close_to_ball: float = 0.75
    dribble_face_ball_tolerance_deg: float = 20.0
    dribble_face_goal_tolerance_deg: float = 10.0
    dribble_kp_angle: float = 1.5
    max_angular_speed: float = 1.0
    min_angular_speed: float = 0.75
    min_linear_speed: float = 0.4
    rotate_vy: float = 0.5
    x_add: float = 0.0
    yaw_add: float = 0.0
    turn_angle_tolerance: float = 0.174
    rotate_ball_x_target: float = 0.45
    rotate_x_kp: float = 1.0
    push_y_kp: float = 2.0
    dribble_push_vx_min_legacy: float = 0.4
    dribble_push_vx_max_legacy: float = 1.2
    dribble_face_goal_enter_tol_y: float = 0.15
    dribble_face_goal_exit_tol_y: float = 0.08
    dribble_face_goal_large_vy: float = 0.45
    dribble_face_goal_small_vy: float = 0.32
    dribble_face_goal_wz_factor_large: float = 1.3
    dribble_face_goal_wz_factor_small: float = 1.1
    obs_default_radius: float = 0.5


@dataclass
class PlannerOutput:
    """规划器输出，与 legacy 接口完全对齐。"""
    cmd_vel: Tuple[float, float, float]  # (vx, vy, wz) 速度命令 (m/s, m/s, rad/s)
    joy: Joy
    planner_info: PlannerInfo
    kick: bool = False
    head_cmd: object = None
    gait_type: int = 0
    dribble_phase: int = 0


class MotionHubPlanner:
    """反振荡运球控制器。

    ========
    设计背景
    ========
    motion_hub_legacy.py 在 gait_type=3 (DRIBBLE) 时容易振荡。根因在于：
    robot 同时试图「面对球」和「面对目标方向」——这两个目标互相耦合，
    vy 和 wz 互为函数，导致 Phase 2↔3 反复跳变，形成极限环 (limit cycle)。

    具体来说，legacy code 的 Phase 3 (face_goal) 中：
      vy = ±vy_mag          （根据 face_goal_error 的符号）
      wz = -vy / constant   （wz 依赖 vy）
    这使得 vy 的切换立即影响 wz，wz 的改变又改变 face_goal_error，
    进而又切换 vy 的符号……形成正反馈振荡回路。加上 hysteresis 在
    large_vy 和 small_vy 之间切换增益，造成不连续的动力系统，
    极易在边界处震荡。

    ========
    反振荡设计
    ========
    本控制器采用五个核心原则：

    1. **序贯目标** — 一次只完成一个目标。
       RECOVER（球在身后）→ APPROACH（远）→ SETTLE（微调）→ PUSH（推），
       严格按顺序完成。每个阶段完成其子目标后，才进入下一阶段。
       这避免了「同时追两只兔子」导致的耦合振荡。

    2. **过阻尼控制** — 所有增益故意选低值。
       系统对每个轴的响应都是过阻尼的（无超调）。
       不使用 hysteresis 切换增益（legacy 的 large_vy / small_vy 切换），
       所有阶段的增益是固定常数。

    3. **前馈主导的推球阶段** —
       一旦进入 PUSH 窗口，前向速度 vx 完全由 power 参数前馈决定：
         vx = vx_min + (vx_max - vx_min) × power
       不做反馈修正。vy 和 wz 只做微微的侧向/朝向修正。
       这样 PUSH 阶段的动力学是开环主导的，不会自激振荡。

    4. **相变迟滞 (hysteresis)** —
       进入 PUSH 窗口的条件（紧窗口：|bx-0.24|<0.10 且 |by|<0.07）
       比退出 PUSH 的条件（松窗口：|bx-0.24|<0.16 且 |by|<0.14）更严格。
       这防止 robot 在 PUSH 边界附近反复进出，消除边界振荡。

    5. **解耦 vy/wz** —
       推球阶段 vy 和 wz 各自独立计算，互不依赖：
         vy  = kp_lateral × by           （纯侧向误差的比例控制）
         wz_ball = kp_ball × atan2(by, bx) （球偏移导致的旋转修正）
         wz_goal = kp_goal × yaw_error    （目标方向导致的旋转修正）
         wz  = clamp(wz_ball + wz_goal)
       vy 不依赖 wz，wz 不依赖 vy。两个修正分量独立叠加，
       不会形成 legacy code 中 vy↔wz 的正反馈回路。

    另外，所有输出速度命令经过 slew rate 限制（_smooth_cmd），
    vy 和 wz 在符号变化时强制先经过零点（cross_zero=True），
    避免在球附近出现左/右或偏航 flip-flop。

    ========
    公共接口
    ========
    与 motion_hub_legacy.py 完全一致：
      planner = MotionHubPlanner(config)
      output = planner.step(vision, action)  # -> PlannerOutput
    """

    # 四个序贯相位
    PHASE_RECOVER = 0   # 球在身后 → 后退找回球
    PHASE_APPROACH = 1  # 球在前方但距离远 → 向球前进
    PHASE_SETTLE = 2    # 球近但不在推球位置 → 微调对准
    PHASE_PUSH = 3      # 球在推球窗口内 → 前馈推球

    # 四个相位的名称映射（debug 输出用）
    _PHASE_NAMES = {0: "RECOVER", 1: "APPROACH", 2: "SETTLE", 3: "PUSH"}

    def __init__(self, config: MotionCommConfig | None = None, debug: bool = False) -> None:
        self.config = config or MotionCommConfig()
        self._last_cmd = (0.0, 0.0, 0.0)
        # 迟滞状态：
        # _pushing: 一旦进入 PUSH，保持为 True 直到球离开松窗口
        # _approaching: 一旦进入 APPROACH，保持为 True 直到球距显著减小
        self._pushing = False
        self._approaching = False
        # Debug 模式：设为 True 或设置环境变量 MH_DEBUG=1 可启用。
        # 启用后每步输出内部中间量到 stderr，用 "[MH]" 前缀标记，
        # 运行时可通过 2>&1 | grep '\[MH\]' 过滤。
        self._debug = debug or os.environ.get("MH_DEBUG", "0") == "1"
        self._step_cnt = 0  # 步数计数器（debug 用）

    def _dbg(self, *args) -> None:
        """输出 debug 信息到 stderr，以 [MH] 为前缀，方便 grep 过滤。"""
        if self._debug:
            print(f"[MH]", *args, file=sys.stderr, flush=True)

    # =========================================================================
    # 公共接口
    # =========================================================================

    def step(self, vision: VisionInfo, action: ActionCommand) -> PlannerOutput:
        """主步进函数。输入视觉信息和动作命令，输出速度命令。

        参数:
            vision: 视觉信息，包含 robot 位姿、球的位置（全局和局部）
            action: 动作命令，bodyCmd 的 gait_type 决定控制模式
        返回:
            PlannerOutput: 包含 cmd_vel, joy, planner_info 等
        """
        joy = Joy()
        body = action.bodyCmd if action.bodyCmd is not None else BodyCommand()
        robot = self._robot_global(vision.robot_pos)
        ball_global = [vision.ball_global.x / 100.0, vision.ball_global.y / 100.0]
        ball_field = [vision.ball_field.x / 100.0, vision.ball_field.y / 100.0]
        # action_global: [target_x, target_y, target_yaw, power] — 单位 m, rad
        action_global = [
            body.x / 100.0,
            body.y / 100.0,
            _deg_to_rad(body.t),
            float(getattr(body, "power", 0.0)),
        ]
        gait_type = int(getattr(body, "gait_type", BodyCommand.CROUCH))
        obstacles = self._obstacles(vision)
        vel: List[float] = [0.0, 0.0, 0.0]
        phase: int = self.PHASE_RECOVER
        prev_phase: int = getattr(self, "_prev_phase", -1)
        kick: bool = False

        self._step_cnt += 1
        self._dbg(f"━━━ step={self._step_cnt} gait={gait_type} ━━━")
        if gait_type == BodyCommand.DRIBBLE:
            self._dbg(
                f"  ball_field=({ball_field[0]:.3f},{ball_field[1]:.3f}) "
                f"dist={math.hypot(ball_field[0], ball_field[1]):.3f} "
                f"robot_yaw={robot[2]:.3f}rad({math.degrees(robot[2]):.1f}°) "
                f"target_yaw={action_global[2]:.3f}rad({math.degrees(action_global[2]):.1f}°) "
                f"power={action_global[3]:.2f} "
                f"pushing={self._pushing}"
            )

        if gait_type == BodyCommand.CROUCH:
            # gait_type 0: 蹲伏，不动
            vel = [0.0, 0.0, 0.0]
            self._pushing = False
            self._approaching = False
        elif gait_type == BodyCommand.WALK_POS:
            # gait_type 1: 走到目标位姿
            self._pushing = False
            self._approaching = False
            target = action_global[:3]
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            vel = self.generate_velocity(robot, target)
            # 到达目标时停止（与 legacy 行为一致）
            dx = robot[0] - action_global[0]
            dy = robot[1] - action_global[1]
            dz = _adjust_rad(robot[2] - action_global[2])
            if math.hypot(dx, dy) < self.config.vel_gen_deadband:
                vel[0] = 0.0
                vel[1] = 0.0
            if abs(dz) < self.config.vel_gen_deadband_yaw:
                vel[2] = 0.0
        elif gait_type == BodyCommand.DRIBBLE:
            # gait_type 3: 运球 — 反振荡设计的核心
            vel, phase = self._dribble(robot, ball_field, action_global)
        elif gait_type == BodyCommand.TURN:
            # gait_type 4: 原地转身
            self._pushing = False
            vel = self._turn_velocity(robot[2], action_global[2])
        elif gait_type == BodyCommand.KICK_BALL:
            # gait_type 2: 踢球（简化实现）
            self._pushing = False
            vel, kick = self._kick_ball(ball_field, action_global)
            joy.x = 1.0 if kick else 0.0
        else:
            self._pushing = False
            vel = [0.0, 0.0, 0.0]

        # 命令平滑，限制每步速度变化量
        vel_raw = (float(vel[0]), float(vel[1]), float(vel[2]))
        vel = self._smooth_cmd(vel)
        self._last_cmd = (float(vel[0]), float(vel[1]), float(vel[2]))

        # Debug: 打印相位、期望速度和最终速度
        if gait_type == BodyCommand.DRIBBLE:
            phase_name = self._PHASE_NAMES.get(phase, str(phase))
            arrow = ""
            if phase != prev_phase and prev_phase >= 0:
                arrow = f" ← {self._PHASE_NAMES.get(prev_phase, str(prev_phase))}"
            self._dbg(
                f"  phase={phase_name}({phase}){arrow} "
                f"desired_vel=({vel_raw[0]:.3f},{vel_raw[1]:.3f},{vel_raw[2]:.3f}) "
                f"final_vel=({self._last_cmd[0]:.3f},{self._last_cmd[1]:.3f},{self._last_cmd[2]:.3f})"
            )
            self._dbg(
                f"  push_window: bx_err={ball_field[0] - self.config.dribble_target_bx:+.3f} "
                f"by_err={ball_field[1]:+.3f} "
                f"enter=({self.config.dribble_push_enter_bx_tol},{self.config.dribble_push_enter_by_tol}) "
                f"exit=({self.config.dribble_push_exit_bx_tol},{self.config.dribble_push_exit_by_tol})"
            )
        self._prev_phase = phase

        planner_info = PlannerInfo(
            striker_role_locked=phase >= self.PHASE_PUSH,
            dribble_phase=phase,
        )
        return PlannerOutput(
            cmd_vel=self._last_cmd,
            joy=joy,
            planner_info=planner_info,
            kick=bool(kick or joy.x > 0.5),
            head_cmd=action.headCmd,
            gait_type=gait_type,
            dribble_phase=phase,
        )

    # =========================================================================
    # 通用速度生成（与 legacy 对齐）
    # =========================================================================

    def generate_velocity(
        self, current_pose: Sequence[float], target_pose: Sequence[float]
    ) -> List[float]:
        """根据当前位姿和目标位姿，生成速度命令。

        将全局误差转换到机器人局部坐标系，然后对各轴做 P 控制 + 死区。
        """
        if len(current_pose) < 3 or len(target_pose) < 3:
            return [0.0, 0.0, 0.0]
        cfg = self.config
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y, target_yaw = target_pose[:3]
        e_x_global = target_x - current_x
        e_y_global = target_y - current_y
        angle_error = _adjust_rad(target_yaw - current_yaw)
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = e_x_global * cos_yaw + e_y_global * sin_yaw
        e_y_local = -e_x_global * sin_yaw + e_y_global * cos_yaw
        return [
            self._axis_velocity(e_x_local, cfg.vel_gen_deadband, cfg.vel_gen_kp, cfg.vel_gen_vx_min, cfg.vel_gen_vx_max),
            self._axis_velocity(e_y_local, cfg.vel_gen_deadband, cfg.vel_gen_kp, cfg.vel_gen_vy_min, cfg.vel_gen_vy_max),
            self._axis_velocity(angle_error, cfg.vel_gen_deadband_yaw, cfg.vel_gen_kp_yaw, cfg.vel_gen_wz_min, cfg.vel_gen_wz_max),
        ]

    @staticmethod
    def _axis_velocity(
        error: float, deadband: float, kp: float, v_min: float, v_max: float
    ) -> float:
        """单轴 P 控制 + 死区。

        死区范围内输出 0，防止微小误差导致抖动。
        死区外输出 kp * error，并 clamp 到 [v_min, v_max] 或 [-v_max, -v_min]，
        保证一旦有输出就有足够大的速度（克服静摩擦的思想）。
        """
        if abs(error) < deadband:
            return 0.0
        raw = kp * error
        if raw > 0:
            return _clamp(raw, v_min, v_max)
        return _clamp(raw, -v_max, -v_min)

    def avoid_obstacles_apf(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
        obstacles: Sequence[Sequence[float]],
        influence_radius: float = 1.7,
        rep_gain: float = 0.5,
    ) -> List[float]:
        """人工势场法避障。

        在目标方向上叠加侧向偏移，绕开障碍物。
        与 legacy 实现一致。
        """
        if len(current_pose) < 3 or len(target_pose) < 3 or not obstacles:
            return list(target_pose)
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y = target_pose[:2]
        dx = target_x - current_x
        dy = target_y - current_y
        target_dist = math.hypot(dx, dy)
        if target_dist < 0.3:
            return list(target_pose)

        # 目标方向的单位向量和侧向单位向量
        tx_g = dx / target_dist
        ty_g = dy / target_dist
        lx_g = -ty_g
        ly_g = tx_g
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = dx * cos_yaw + dy * sin_yaw
        e_y_local = -dx * sin_yaw + dy * cos_yaw
        tx_l = e_x_local / target_dist
        ty_l = e_y_local / target_dist

        f_left = 0.0
        f_right = 0.0
        for obs in obstacles:
            if len(obs) < 3:
                continue
            ox, oy, radius = obs[:3]
            d_long = ox * tx_l + oy * ty_l
            if d_long < 0:
                continue
            rho = math.hypot(ox, oy) - radius
            if rho >= influence_radius or rho < 0.01:
                continue
            d_perp = ox * ty_l - oy * tx_l
            force = rep_gain * (1.0 / rho - 1.0 / influence_radius) / (rho * rho)
            if abs(d_perp) < 0.05 or d_perp > 0:
                f_right += force
            else:
                f_left += force

        lateral_shift = 0.0
        if f_left > f_right:
            lateral_shift = -f_left
        elif f_right > f_left:
            lateral_shift = f_right
        elif f_left > 0:
            lateral_shift = f_right
        lateral_shift *= min(1.0, target_dist / 1.0)
        lateral_shift = _clamp(lateral_shift, -1.0, 1.0)
        out = list(target_pose)
        out[0] = target_x + lateral_shift * lx_g
        out[1] = target_y + lateral_shift * ly_g
        return out

    # =========================================================================
    # 运球控制器 (gait_type=3) — 反振荡设计的核心
    # =========================================================================

    def _dribble(
        self,
        robot: Sequence[float],
        ball_field: Sequence[float],
        action_global: Sequence[float],
    ) -> Tuple[List[float], int]:
        """序贯相位运球控制器。

        ======
        输入
        ======
        robot[2]:        机器人当前的全局朝向 (rad)
        ball_field[0,1]: 球在机器人局部坐标系下的位置 (m)
                         bx 为前方距离，by 为侧向偏移（正=左，负=右）
        action_global[2]: 期望的推球方向（全局 yaw, rad）
        action_global[3]: 推球力度 power [0, 1]

        ==========
        相位流转
        ==========
          RECOVER (0)   ← 球在身后 (bx < -0.02)
            │  bx >= -0.02
            ▼
          [大偏航差?  abs(yaw_error) > 1.0 rad → SETTLE 优先旋转]
            │
            ▼
          APPROACH (1)  ← 球距 >0.58m（进）/ >0.52m（出，迟滞）
            │  ball_dist ≤ 0.52（松条件）
            ▼
          SETTLE (2)    ← 球近但未进入推球窗口
            │  球进入 PUSH 窗口（紧条件）
            ▼
          PUSH (3)      ← 前馈推球
            │  球离开 PUSH 窗口（松条件，有迟滞）
            ▼
          SETTLE 或 APPROACH

        注意：侧面偏移（|by| 大）不触发 RECOVER，由 APPROACH/SETTLE 的
        vy 分量处理。只有球确实在身后才需要后退找球。

        关键反振荡机制：
        - PUSH → SETTLE 的退出条件比 SETTLE → PUSH 的进入条件宽松（迟滞），
          防止在推球窗口边界反复跳变。
        - 每个相位完成其子目标后才流转，不会「同时做两件事」。
        """
        cfg = self.config
        target_yaw = float(action_global[2])
        power = _clamp(float(action_global[3]) if len(action_global) > 3 else 0.5, 0.0, 1.0)

        bx = float(ball_field[0])
        by = float(ball_field[1])
        ball_dist = math.hypot(bx, by)
        robot_yaw = float(robot[2])
        yaw_error = _adjust_rad(target_yaw - robot_yaw)

        # ---- Phase: RECOVER ----
        # 球在身后：后退+旋转，把球找回身前。
        # 注意：侧面偏移（|by| 大）不触发 RECOVER，APPROACH 的 vy 分量可以处理。
        # 只有球确实在身后（bx < -0.02）才需要后退。
        if bx < cfg.dribble_recover_bx_min:
            self._dbg(f"  → RECOVER: bx={bx:.3f}<{cfg.dribble_recover_bx_min}")
            self._pushing = False
            self._approaching = False
            return self._recover_ball(bx, by), self.PHASE_RECOVER

        # ---- 大偏航差：先旋转再逼近 ----
        # 当偏航误差 > 1.0 rad (~57°) 时，无论球距多少都先原地旋转。
        # 否则 APPROACH 边冲边转会浪费路程，且靠近球后仍需大量旋转。
        # 进入 SETTLE(yaw_priority) 专注旋转，平移压低到近乎为零。
        if abs(yaw_error) > 1.0:
            self._dbg(
                f"  → SETTLE(yaw_priority): "
                f"abs_yaw_err={abs(yaw_error):.2f}rad({math.degrees(abs(yaw_error)):.1f}°) > 1.0, rotate first"
            )
            self._pushing = False
            self._approaching = False
            return self._settle_ball(bx, by, yaw_error), self.PHASE_SETTLE

        # ---- Phase: APPROACH ----
        # 球在前方但距离较远。进入/退出有迟滞。
        if self._approaching:
            in_approach = ball_dist > cfg.dribble_approach_exit_dist
        else:
            in_approach = ball_dist > cfg.dribble_approach_enter_dist
        if in_approach:
            self._dbg(f"  → APPROACH: ball_dist={ball_dist:.3f} (hyst={'exit' if self._approaching else 'enter'})")
            self._pushing = False
            self._approaching = True
            return self._approach_ball(bx, by, ball_dist, yaw_error), self.PHASE_APPROACH
        self._approaching = False

        # ---- 检查推球窗口（带迟滞） ----
        in_push = self._in_push_window(bx, by)
        bx_err = abs(bx - cfg.dribble_target_bx)
        if self._pushing:
            self._dbg(
                f"  push_window(hyst=exit): bx_err={bx_err:.3f}≤{cfg.dribble_push_exit_bx_tol}? "
                f"by_err={abs(by):.3f}≤{cfg.dribble_push_exit_by_tol}? → {in_push}"
            )
        else:
            self._dbg(
                f"  push_window(hyst=enter): bx_err={bx_err:.3f}≤{cfg.dribble_push_enter_bx_tol}? "
                f"by_err={abs(by):.3f}≤{cfg.dribble_push_enter_by_tol}? → {in_push}"
            )

        if in_push:
            # ---- Phase: PUSH ----
            # 球在推球窗口内：前馈推球。
            self._pushing = True
            return self._push_ball(bx, by, target_yaw, yaw_error, power), self.PHASE_PUSH

        # ---- Phase: SETTLE ----
        # 球近但不在推球窗口内：微调球的位置和机器人朝向。
        self._dbg(f"  → SETTLE: ball_dist={ball_dist:.3f} yaw_err={yaw_error:.3f}rad({math.degrees(yaw_error):.1f}°)")
        self._pushing = False
        return self._settle_ball(bx, by, yaw_error), self.PHASE_SETTLE

    def _recover_ball(self, bx: float, by: float) -> List[float]:
        """RECOVER 阶段：球在身后 — 后退并转向球。

        控制策略：
        - vx: 后退（负值），幅度与 bx 偏离 target_bx 的程度成正比
        - vy: 向球的方向侧移
        - wz: 旋转使机器人面向球

        所有速度都限制在很小的范围内，防止因快速移动而丢失球。
        """
        cfg = self.config
        vx = _clamp(
            cfg.dribble_recover_vx_kp * (bx - cfg.dribble_target_bx),
            -cfg.dribble_recover_vx_max,
            0.04,  # 允许微微前进（球刚刚在身后一点点时）
        )
        vy = _clamp(
            cfg.dribble_recover_vy_kp * by,
            -cfg.dribble_recover_vy_max,
            cfg.dribble_recover_vy_max,
        )
        ball_angle = math.atan2(by, max(abs(bx), 0.10))
        wz = _clamp(
            cfg.dribble_recover_wz_kp * ball_angle,
            -cfg.dribble_recover_wz_max,
            cfg.dribble_recover_wz_max,
        )
        return [vx, vy, wz]

    def _approach_ball(self, bx: float, by: float, ball_dist: float, yaw_error: float) -> List[float]:
        """APPROACH 阶段：球距离较远 — 向球前进并粗调对准。

        控制策略：
        - vx: 与 ball_dist（总距离）成正比，而不是仅看 bx_error。
              这是因为球可能在侧向很远但 bx 已经接近 target_bx，
              如果只看 bx_error 会导致 vx=0，机器人只侧移不前进，
              纯侧移闭合 3m 距离太慢。用 ball_dist 保证始终有前向分量。
        - vy: 与 by 成正比，把球往中间收
        - wz: 与 yaw_error 成正比，粗调朝向目标方向

        增益比 SETTLE 略高，但仍然是过阻尼的。
        """
        cfg = self.config
        # vx 基于总距离而非 bx 误差 —— 这样球在侧向远处时也能前进
        vx = _clamp(
            cfg.dribble_approach_vx_kp * max(ball_dist - cfg.dribble_target_bx, 0.0),
            0.0,
            cfg.dribble_approach_vx_max,
        )
        vy = _clamp(
            cfg.dribble_approach_vy_kp * by,
            -cfg.dribble_approach_vy_max,
            cfg.dribble_approach_vy_max,
        )
        wz = _clamp(
            cfg.dribble_approach_wz_kp * yaw_error,
            -cfg.dribble_approach_wz_max,
            cfg.dribble_approach_wz_max,
        )
        return [vx, vy, wz]

    def _settle_ball(self, bx: float, by: float, yaw_error: float) -> List[float]:
        """SETTLE 阶段：球近但不在推球位置 — 微调对准。

        根据偏航误差大小分两档：
        - |yaw_error| > 0.25 rad (~14°)：优先旋转，压低平移。
          避免「边转边跑」导致球在视野里绕圈卡死。
        - |yaw_error| ≤ 0.25 rad：精细微调，低增益防振荡。
          此时允许负 vx（后退）—— 当 bx 远大于 target_bx 时，
          机器人需要后退来拉出正确的推球距离。

        vy 和 wz 完全独立，不存在 legacy code 中的 vy↔wz 耦合。
        """
        cfg = self.config
        abs_yaw_err = abs(yaw_error)
        yaw_priority = abs_yaw_err > 0.25  # 偏航误差 > ~14° → 优先旋转

        bx_error = bx - cfg.dribble_target_bx
        if yaw_priority:
            # 大偏航误差：vx=0 原地旋转，压低侧移
            vx = 0.0
            vy_scale = 0.25
            wz_max = 0.55
            wz_kp = 0.55
        else:
            # 小偏航误差：精细微调，允许后退
            vy_scale = 1.0
            wz_max = cfg.dribble_settle_wz_max
            wz_kp = cfg.dribble_settle_wz_kp
            # 精细微调：bx 太远时允许后退拉距离
            vx_raw = cfg.dribble_settle_vx_kp * bx_error
            vx = _clamp(
                vx_raw,
                -cfg.dribble_settle_vx_max * 0.6,  # 后退速度上限为前进的 60%
                cfg.dribble_settle_vx_max,
            )
        vy = _clamp(
            cfg.dribble_settle_vy_kp * by * vy_scale,
            -cfg.dribble_settle_vy_max,
            cfg.dribble_settle_vy_max,
        )
        wz = _clamp(
            wz_kp * yaw_error,
            -wz_max,
            wz_max,
        )
        self._dbg(
            f"    SETTLE detail: yaw_priority={yaw_priority} "
            f"abs_yaw_err={abs_yaw_err:.3f}rad({math.degrees(abs_yaw_err):.1f}°) "
            f"bx_err={bx_error:+.3f} vy_scale={vy_scale} wz_max={wz_max}"
        )
        return [vx, vy, wz]

    def _push_ball(
        self, bx: float, by: float, target_yaw: float, yaw_error: float, power: float
    ) -> List[float]:
        """PUSH 阶段：前馈主导的推球。

        反振荡的关键——前向速度是前馈的：
            forward = vx_min + (vx_max - vx_min) × power
        不做反馈调整。这意味着机器人一旦进入推球窗口，
        就以固定速度向前推进，不会因为微小的球位置变化而改变速度。

        vy 和 wz 只用小增益做微调，且互相解耦：
        - vy: 纯 P 控制，kp 很小（0.35），只对侧向偏移做微弱修正
        - wz_ball: 球偏移带来的旋转修正，用于保持球在正前方
        - wz_goal: 目标方向带来的旋转修正，用于微调推球方向
        - wz = clamp(wz_ball + wz_goal)

        注意：vy 和 wz 完全独立，vy 不参与 wz 的计算，wz 也不参与 vy 的计算。
        这从根本上消除了 legacy code 中 vy = f(wz), wz = g(vy) 导致的耦合振荡。
        """
        cfg = self.config

        # 前馈前向速度
        forward = cfg.dribble_push_vx_min + (cfg.dribble_push_vx_max - cfg.dribble_push_vx_min) * power

        # 微弱侧向修正
        vy_raw = cfg.dribble_push_lateral_kp * by
        vy = _clamp(vy_raw, -cfg.dribble_push_vy_max, cfg.dribble_push_vy_max)

        # 微弱旋转修正（两个独立分量）
        wz_ball_raw = cfg.dribble_push_ball_wz_kp * math.atan2(by, max(bx, 0.10))
        wz_ball = _clamp(wz_ball_raw, -0.10, 0.10)
        wz_goal_raw = cfg.dribble_push_goal_wz_kp * yaw_error
        wz_goal = _clamp(wz_goal_raw, -cfg.dribble_push_wz_max, cfg.dribble_push_wz_max)
        wz = _clamp(wz_ball + wz_goal, -cfg.dribble_push_wz_max, cfg.dribble_push_wz_max)

        self._dbg(
            f"    PUSH detail: "
            f"forward_feed={forward:.3f} (power={power:.2f}) "
            f"vy: raw={vy_raw:.3f}→clamp={vy:.3f} "
            f"wz_ball: raw={wz_ball_raw:.3f}→clamp={wz_ball:.3f} "
            f"wz_goal: raw={wz_goal_raw:.3f}→clamp={wz_goal:.3f} "
            f"wz_sum={wz_ball + wz_goal:.3f}→clamp={wz:.3f}"
        )

        return [forward, vy, wz]

    def _in_push_window(self, bx: float, by: float) -> bool:
        """检查球是否在推球窗口内，带迟滞（hysteresis）。

        ============
        迟滞设计
        ============
        进入 PUSH 的条件（紧窗口）：
            |bx - target_bx| ≤ enter_bx_tol  (0.10)
            |by|           ≤ enter_by_tol  (0.07)

        退出 PUSH 的条件（松窗口）：
            |bx - target_bx| > exit_bx_tol  (0.16)
            或
            |by|           > exit_by_tol  (0.14)

        为什么需要迟滞？
        如果进出条件相同，当球恰好处于阈值附近时，机器人会反复
        在 SETTLE ↔ PUSH 之间切换——每帧的微小观测噪声或运动
        都会导致球的位置在阈值两侧来回跨越。这种高频相位切换
        表现为肉眼可见的振荡（机器人一推一停）。

        通过让退出条件比进入条件更宽松，一旦进入 PUSH 就会
        「锁定」在里面，直到球显著偏离推球位置才退出。
        这消除了边界附近的极限环。
        """
        cfg = self.config
        if self._pushing:
            # 松窗口：已经在推球，不容易退出
            return (
                abs(bx - cfg.dribble_target_bx) <= cfg.dribble_push_exit_bx_tol
                and abs(by) <= cfg.dribble_push_exit_by_tol
            )
        # 紧窗口：必须球位置很好才允许进入推球
        return (
            abs(bx - cfg.dribble_target_bx) <= cfg.dribble_push_enter_bx_tol
            and abs(by) <= cfg.dribble_push_enter_by_tol
        )

    # =========================================================================
    # 踢球控制器 (gait_type=2) — 简化实现
    # =========================================================================

    def _kick_ball(
        self, ball_field: Sequence[float], action_global: Sequence[float]
    ) -> Tuple[List[float], bool]:
        """踢球控制器（简化实现）。

        球非常近且居中时踢出；否则用 SETTLE 对准。
        用户提到 gait_type=2 不是当前重点，故此实现从简。
        """
        cfg = self.config
        bx = float(ball_field[0])
        by = float(ball_field[1])
        yaw_error = _adjust_rad(float(action_global[2]))
        if bx <= 0.26 and abs(by) <= cfg.dribble_push_enter_by_tol:
            return [0.0, 0.0, 0.0], True
        if bx < cfg.dribble_recover_bx_min:
            return self._recover_ball(bx, by), False
        return self._settle_ball(bx, by, yaw_error), False

    # =========================================================================
    # 命令平滑（slew rate limiting）
    # =========================================================================

    def _smooth_cmd(self, target: Sequence[float]) -> List[float]:
        """对速度命令做 slew rate 限制。

        防止相邻两帧的速度命令变化过大，保证运动的平滑性。
        vy 和 wz 设置 cross_zero=True：当符号变化时强制先过零，
        避免在球附近出现左/右或偏航方向的 flip-flop 振荡。
        """
        cfg = self.config
        desired = (
            float(target[0]) if len(target) > 0 else 0.0,
            float(target[1]) if len(target) > 1 else 0.0,
            float(target[2]) if len(target) > 2 else 0.0,
        )
        prev = self._last_cmd
        return [
            self._slew_axis(prev[0], desired[0], cfg.cmd_slew_vx, cross_zero=False),
            self._slew_axis(prev[1], desired[1], cfg.cmd_slew_vy, cross_zero=True),
            self._slew_axis(prev[2], desired[2], cfg.cmd_slew_wz, cross_zero=True),
        ]

    @staticmethod
    def _slew_axis(
        previous: float, target: float, delta_limit: float, cross_zero: bool
    ) -> float:
        """单轴 slew rate 限制。

        参数:
            previous: 上一帧的速度命令
            target: 期望的速度命令
            delta_limit: 每帧允许的最大变化量
            cross_zero: 如果为 True 且 target 与 previous 符号相反，
                        则本帧目标强制为零（先过零，下帧再往反方向加速）。
                        这避免了符号频繁翻转导致的抖动。
        """
        if delta_limit <= 0.0:
            return float(target)
        if cross_zero and previous * target < 0.0:
            target = 0.0
        delta = float(target) - float(previous)
        return float(previous) + _clamp(delta, -delta_limit, delta_limit)

    # =========================================================================
    # 转身控制器 (gait_type=4)
    # =========================================================================

    def _turn_velocity(self, current_yaw: float, target_yaw: float) -> List[float]:
        """原地转身到目标朝向。"""
        cfg = self.config
        err = _adjust_rad(target_yaw - current_yaw)
        if abs(err) <= cfg.turn_angle_tolerance:
            return [0.0, 0.0, 0.0]
        return [0.0, 0.0, _clamp(cfg.dribble_kp_angle * err, -cfg.max_angular_speed, cfg.max_angular_speed)]

    # =========================================================================
    # 工具函数
    # =========================================================================

    @staticmethod
    def _robot_global(robot_pos: Vector3) -> List[float]:
        """将 robot 位姿从 cm/deg 转换为 m/rad。"""
        return [robot_pos.x / 100.0, robot_pos.y / 100.0, _deg_to_rad(robot_pos.z)]

    def _obstacles(self, vision: VisionInfo) -> List[List[float]]:
        """提取障碍物列表，单位转换为 m。"""
        if not vision.see_obstacle:
            return []
        return [
            [obs.x / 100.0, obs.y / 100.0, self.config.obs_default_radius]
            for obs in vision.obstacles_field
        ]

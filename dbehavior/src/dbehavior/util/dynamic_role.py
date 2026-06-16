from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Protocol, TYPE_CHECKING

import math
import rospy
import sys

from dmsgs.msg import BehaviorInfo
from dbehavior.util.mathutil import (Inf, abs_angle_diff, degree_between,
                                     get_dis)
from dbehavior.util.vecpos import VecPos

_REPO_ROOT = Path(__file__).resolve().parents[4]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from team_strategy.role_allocation import (
    TeamRobot,
    allocate_role_names,
    role_order_for_count,
)

if TYPE_CHECKING:
    from dbehavior.core import DBlackboard


class RoleScoreStrategy(Protocol):
    # 评估接口：给定黑板、机器人编号和对应状态，返回一个“越小越优”的分数。
    name: str

    def score(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        ...


@dataclass
class RobotCandidate:
    # 动态分配阶段统一使用的候选机器人结构。
    # score 由当前策略计算，后续日志和排序都复用这里的数据。
    robot_id: int
    pos_x: float
    pos_y: float
    source: str
    info: Any
    attack_right: bool = True
    score: float = Inf

    def forward_x(self) -> float:
        """归一化 x：正 x = 朝向对方球门，与 attack_right 解耦。"""
        return self.pos_x if self.attack_right else -self.pos_x

    def snapshot(self) -> tuple:
        return (self.robot_id, self.pos_x, self.pos_y, self.source, self.attack_right, self.score)


class XOrderScoreStrategy:
    # 旧策略：只根据进攻方向上的 x 排序选 striker。
    name: str = 'x-order'

    def score(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        x = getattr(getattr(info, 'robot_pos', None), 'x', 0.0)
        # attack_right=True 时，x 越大越靠近对方半场；
        # 这里统一转成“分数越小越好”的形式。
        if bb.param.attack_right:
            return -x
        return x


class BallDistanceScoreStrategy:
    # 距离策略：谁离球最近，谁优先成为 striker。
    name: str = 'ball-distance'

    def score(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        # 没看到球时直接判为无穷大，不参与 striker 竞争。
        # \TODO:    后续可以引入队友信息辅助观测！
        if not getattr(info, 'see_ball', False):
            return Inf
        return bb.estimate_robot_to_ball_distance(
            VecPos.from_vector3(info.robot_pos),
            VecPos.from_vector3(info.ball_global))


class BallTimeScoreStrategy:
    # 耗时策略：估算“从当前状态到具备处理球能力”还需要多久。
    name: str = 'ball-time'

    def score(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        # 和距离策略一致，必须先看到球才参与评估。
        if not getattr(info, 'see_ball', False):
            return Inf
        return bb.estimate_robot_to_ball_time(
            VecPos.from_vector3(info.robot_pos),
            VecPos.from_vector3(info.ball_global),
            bb.attack_target)


class FixedIdScoreStrategy:
    # 伪动态分配：直接按 ID 编号固定映射角色。
    name: str = 'fixed-id'

    def score(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        return robot_id


class ScoreBasedRoleAllocator:
    """
    动态角色分配器。

    设计重点：
    1. 只把“谁当 striker”抽成可切换策略；
    2. supporter / defender / goalkeeper 仍尽量保持旧的 x 排序逻辑；
    3. 这样修改范围小，行为也更稳定。
    """

    name: str = 'score-based'

    def __init__(self, striker_strategy: str = 'ball-time') -> None:
        self.striker_strategy_name = striker_strategy
        self.last_striker_id: Optional[int] = None
        # 所有 striker 评估策略都注册在这里，方便通过参数切换。
        self.strategies = {
            'x-order': XOrderScoreStrategy(),
            'ball-distance': BallDistanceScoreStrategy(),
            'ball-time': BallTimeScoreStrategy(),
            'fixed-id': FixedIdScoreStrategy(),
        }
        self.striker_strategy = self.strategies.get(
            striker_strategy, self.strategies['ball-time'])
        if striker_strategy not in self.strategies:
            rospy.logerr(
                'ScoreBasedRoleAllocator: unknown striker strategy "{}", fallback to ball-time.'.format(
                    striker_strategy))
            self.striker_strategy_name = 'ball-time'

    @property
    def name(self) -> str:
        return '{}:{}'.format(self.__class__.name, self.striker_strategy_name)

    @staticmethod
    def role_order_for_count(robot_count: int) -> List[int]:
        """
        根据在线人数给出角色分配顺序。

        注意这里保留了原有工程约定：
        - 2 人时优先 striker + defender
        - 3 人时优先 striker + shadow_striker + defender，便于仿真中直接看到进攻接应三角。
        - 4 人时再加入 goalkeeper。
        """
        # \FIXME:   为了测试影子前锋的逻辑，一台机器的时候当守门员
        #           两台机器的时候是前锋和影子前锋
        if robot_count <= 1:
            return [BehaviorInfo.ROLE_STRIKER]
            # return [BehaviorInfo.ROLE_GOALIE]
            # return [BehaviorInfo.ROLE_SHADOW_STRIKER]
        if robot_count == 2:
            return [
                BehaviorInfo.ROLE_STRIKER,
                BehaviorInfo.ROLE_DEFENDER,
                # BehaviorInfo.ROLE_SHADOW_STRIKER,
                # BehaviorInfo.ROLE_GOALIE,
            ]
        if robot_count == 3:
            return [
                BehaviorInfo.ROLE_STRIKER,
                BehaviorInfo.ROLE_SHADOW_STRIKER,
                BehaviorInfo.ROLE_DEFENDER,
            ]
        return [
            BehaviorInfo.ROLE_STRIKER,
            BehaviorInfo.ROLE_SHADOW_STRIKER,
            BehaviorInfo.ROLE_DEFENDER,
            BehaviorInfo.ROLE_GOALIE,
        ]

    def score_robot(self, bb: "DBlackboard", robot_id: int, info: Any) -> float:
        return self.striker_strategy.score(bb, robot_id, info)

    def _x_sorted_candidates(
        self,
        candidates: List[RobotCandidate],
    ) -> List[RobotCandidate]:
        # 按每个候选人各自归一化后的 forward_x 排序（正 x = 朝向对方球门），
        # 使得左右攻的候选人在同一参考系下可比，非 striker 角色分配不再受己方进攻方向影响。
        return sorted(candidates, key=lambda c: (-c.forward_x(), c.pos_y, c.robot_id))

    def _collect_candidates(self, bb: "DBlackboard") -> List[RobotCandidate]:
        candidates: List[RobotCandidate] = []
        seen_robot_ids = set()

        # 先从 TeamInfo 收集所有在线且有效的机器人。
        for robot_id in range(1, bb.param.num_player + 1):
            info = bb.get_team_info(robot_id)
            if info is None:
                continue
            candidates.append(
                RobotCandidate(
                    robot_id=robot_id,
                    pos_x=info.robot_pos.x,
                    pos_y=info.robot_pos.y,
                    source='team_info',
                    attack_right=info.attack_right,
                    info=info,
                ))
            seen_robot_ids.add(robot_id)

        # Single-robot bringup compatibility: when TeamInfo is unavailable, we
        # still allow the local robot to enter the pipeline with its own pose.
        if bb.id not in seen_robot_ids:
            self_pos = bb.vision_info.robot_pos
            if any(abs(value) > 1e-6 for value in (self_pos.x, self_pos.y, self_pos.z)):
                # 单机调试或者 TeamInfo 尚未建立时，允许本机直接参与动态角色流程。
                candidates.append(
                    RobotCandidate(
                        robot_id=bb.id,
                        pos_x=self_pos.x,
                        pos_y=self_pos.y,
                        source='local_vision',
                        attack_right=bb.param.attack_right,
                        info=bb.vision_info,
                    ))
                rospy.logerr_throttle(
                    5.0,
                    'ScoreBasedRoleAllocator: using local vision pose for robot {} because TeamInfo is unavailable.'.format(
                        bb.id))

        return candidates

    def _to_shared_candidate(
        self,
        candidate: RobotCandidate,
        bb: "DBlackboard",
    ) -> TeamRobot:
        info = candidate.info
        robot_pos = getattr(info, 'robot_pos', None)
        yaw_deg = float(getattr(robot_pos, 'z', 0.0))
        sees_ball = bool(getattr(info, 'see_ball', False))
        ball_global = getattr(info, 'ball_global', None)
        ball_xy = None
        if sees_ball and ball_global is not None:
            ball_xy = (float(ball_global.x), float(ball_global.y))

        return TeamRobot(
            robot_id=candidate.robot_id,
            pos_x=float(candidate.pos_x),
            pos_y=float(candidate.pos_y),
            yaw=math.radians(yaw_deg),
            sees_ball=sees_ball,
            ball_xy=ball_xy,
            attack_right=bool(candidate.attack_right),
            source=candidate.source,
        )

    def allocate(self, bb: "DBlackboard", exclude_robot_id: Optional[int] = None) -> Dict[int, int]:
        candidates = self._collect_candidates(bb)
        full_count = len(candidates)
        if not candidates:
            rospy.logerr_throttle(
                5.0,
                'ScoreBasedRoleAllocator: no online robots with TeamInfo or local vision pose.')
            return {}

        attack_right = bb.param.attack_right
        shared_candidates = [
            self._to_shared_candidate(candidate, bb)
            for candidate in candidates
        ]
        fixed_id_map = {
            int(rid_str): str(role_name)
            for rid_str, role_name in bb.param.dynamic_role_fixed_id_map.items()
        }
        shared_allocation = allocate_role_names(
            shared_candidates,
            striker_strategy=self.striker_strategy_name,
            fixed_id_map=fixed_id_map,
            exclude_robot_id=exclude_robot_id,
            walk_speed=max(float(bb.param.walk_speed), 1e-6),
            turn_speed=max(math.radians(float(bb.param.turn_speed)), 1e-6),
            close_dist=max(float(bb.param.dynamic_role_ball_close_dist), 0.0),
            attack_target_xy=(bb.attack_target.x, bb.attack_target.y),
            previous_striker_id=exclude_robot_id or self.last_striker_id,
            striker_switch_margin=max(
                float(getattr(bb.param, 'dynamic_role_striker_switch_margin', 0.5)),
                0.0),
            striker_switch_ratio=max(
                float(getattr(bb.param, 'dynamic_role_striker_switch_ratio', 0.2)),
                0.0),
        )

        if exclude_robot_id is not None:
            self.last_striker_id = exclude_robot_id
        else:
            for robot_id, role_name in shared_allocation.items():
                if role_name == 'striker':
                    self.last_striker_id = robot_id
                    break

        score_by_id = {candidate.robot_id: candidate.score for candidate in shared_candidates}
        for candidate in candidates:
            candidate.score = score_by_id.get(candidate.robot_id, Inf)

        allocation: Dict[int, int] = {
            robot_id: bb.param.role_name_to_enum(role_name)
            for robot_id, role_name in shared_allocation.items()
        }
        ordered = sorted(
            candidates,
            key=lambda candidate: (
                allocation.get(candidate.robot_id, BehaviorInfo.ROLE_OTHER),
                candidate.score,
                -candidate.forward_x(),
                candidate.pos_y,
                candidate.robot_id,
            ),
        )

        role_order = [
            bb.param.role_name_to_enum(role_name)
            for role_name in role_order_for_count(full_count)
        ]
        if exclude_robot_id is not None:
            role_order = [role for role in role_order if role != BehaviorInfo.ROLE_STRIKER]

        self.last_debug_snapshot: Dict[str, Any] = {
            'attack_right': attack_right,
            'online': [candidate.snapshot() for candidate in ordered],
            'role_order': list(role_order),
            'allocation': dict(allocation),
            'striker_strategy': self.striker_strategy_name,
            'previous_striker_id': self.last_striker_id,
            'candidate_scores': {
                candidate.robot_id: candidate.score for candidate in candidates
            },
        }

        rospy.logerr_throttle(
            5.0,
            'ScoreBasedRoleAllocator allocation [{}]: {}'.format(self.striker_strategy_name, {
                rid: bb.param.role_enum_to_name(role)
                for rid, role in allocation.items()
            }))
        return allocation


class XOrderRoleAllocator(ScoreBasedRoleAllocator):
    # 兼容旧入口：外部如果还显式构造 XOrderRoleAllocator，行为保持不变。
    def __init__(self) -> None:
        super(XOrderRoleAllocator, self).__init__(striker_strategy='x-order')


def build_role_allocator(strategy_name: Optional[str]) -> ScoreBasedRoleAllocator:
    # 工厂函数：统一从字符串参数构造分配器。
    strategy = (strategy_name or 'ball-time').strip().lower()
    return ScoreBasedRoleAllocator(strategy)

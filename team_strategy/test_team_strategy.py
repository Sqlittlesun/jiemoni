from __future__ import annotations

from team_strategy.role_allocation import ROLE_DEFENDER as ALLOC_DEFENDER
from team_strategy.role_allocation import ROLE_SHADOW_STRIKER as ALLOC_SHADOW
from team_strategy.role_allocation import ROLE_STRIKER as ALLOC_STRIKER
from team_strategy.role_allocation import TeamRobot, allocate_role_names, role_order_for_count
from team_strategy.role_arbitration import ROLE_DEFENDER, ROLE_SUPPORTER
from team_strategy.role_behavior import decide_behavior
from team_strategy.types import Agent, TeamWorldModel


class FakeAgent:
    def __init__(self, robot_id: int = 2) -> None:
        self.robot_id = robot_id

    def get_config(self) -> dict:
        return {
            "id": self.robot_id,
            "league": "M",
            "field_size": {"M": [14.0, 9.0]},
            "formation": {
                "M": {
                    ROLE_SUPPORTER: [-2.0, 1.0, 0.0],
                    ROLE_DEFENDER: [-3.0, 0.0, 0.0],
                }
            },
        }


def _wm(self_id: int, ball_xy: tuple[float, float] | None) -> TeamWorldModel:
    self_agent = Agent(
        number=self_id,
        is_goalkeeper=False,
        pose_xy=(-1.0, 0.0),
        yaw=0.0,
        sees_ball=ball_xy is not None,
        ball_xy=ball_xy,
        time_ball_last_seen=0.0,
        is_upright=True,
        timestamp=0.0,
    )
    return TeamWorldModel(
        self_agent=self_agent,
        teammates=[],
        all_agents=[self_agent],
        team_ball_xy=ball_xy,
        team_ball_valid=ball_xy is not None,
        team_ball_last_update=0.0,
        game_state="STATE_PLAYING",
        set_play=None,
    )


def test_supporter_moves_to_weak_side_when_ball_is_wide() -> None:
    request = decide_behavior(FakeAgent(), _wm(2, (0.0, 2.6)), ROLE_SUPPORTER)

    assert request.skill == "move_to_pose"
    assert request.params["team_context"] == "ATTACK"
    assert request.target_xy is not None
    assert request.target_xy[1] < 0.0


def test_defender_recovers_deep_in_danger_defense() -> None:
    request = decide_behavior(FakeAgent(), _wm(3, (-5.5, 0.6)), ROLE_DEFENDER)

    assert request.skill == "move_to_pose"
    assert request.params["team_context"] == "DANGER_DEFENSE"
    assert request.target_xy is not None
    assert request.target_xy[0] < -5.0


def test_previous_striker_is_kept_without_clear_advantage() -> None:
    robots = [
        TeamRobot(robot_id=1, pos_x=0.0, pos_y=0.0, sees_ball=True, ball_xy=(1.0, 0.0)),
        TeamRobot(robot_id=2, pos_x=0.6, pos_y=0.0, sees_ball=True, ball_xy=(1.0, 0.0)),
    ]

    allocation = allocate_role_names(
        robots,
        striker_strategy="ball-distance",
        previous_striker_id=1,
        striker_switch_margin=0.7,
    )

    assert allocation == {1: ALLOC_STRIKER, 2: ALLOC_DEFENDER}


def test_striker_switches_when_advantage_is_clear() -> None:
    robots = [
        TeamRobot(robot_id=1, pos_x=0.0, pos_y=0.0, sees_ball=True, ball_xy=(1.0, 0.0)),
        TeamRobot(robot_id=2, pos_x=0.6, pos_y=0.0, sees_ball=True, ball_xy=(1.0, 0.0)),
    ]

    allocation = allocate_role_names(
        robots,
        striker_strategy="ball-distance",
        previous_striker_id=1,
        striker_switch_margin=0.2,
    )

    assert allocation == {2: ALLOC_STRIKER, 1: ALLOC_DEFENDER}


def test_three_robot_order_forms_attack_triangle() -> None:
    assert role_order_for_count(3) == [ALLOC_STRIKER, ALLOC_SHADOW, ALLOC_DEFENDER]

    robots = [
        TeamRobot(robot_id=1, pos_x=0.0, pos_y=0.0, sees_ball=True, ball_xy=(0.2, 0.0)),
        TeamRobot(robot_id=2, pos_x=-0.4, pos_y=1.0, sees_ball=True, ball_xy=(0.2, 0.0)),
        TeamRobot(robot_id=3, pos_x=-1.2, pos_y=-1.0, sees_ball=True, ball_xy=(0.2, 0.0)),
    ]

    allocation = allocate_role_names(robots, striker_strategy="ball-distance")

    assert allocation[1] == ALLOC_STRIKER
    assert allocation[2] == ALLOC_SHADOW
    assert allocation[3] == ALLOC_DEFENDER

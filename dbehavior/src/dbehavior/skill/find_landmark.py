"""
找地标行为树分支：先四周转一圈（3 个停止点 0°/120°/240°），
在每个停止点站住扫视；中途一旦看到 YAML 配置的地标类型，
立即中断旋转，头对准地标凝视固定时长后返回 SUCCESS。
"""

from dbehavior.core import Do
from dbehavior.btree.branch import Sequence, DynamicGuardSelector, Parallel
from dbehavior.btree.leaf import Wait, LandmarkSeen, GoalSeen, CircleSeen
from dbehavior.skill import TurnAround, TrackCircle, TrackGoal


class StareAtLandmark(Parallel):
    """跟踪当前可见的最高优先级地标，并持续凝视固定时长。

    内部使用 ``Parallel``（RESUME 编排器 + SEQUENCE 策略）同时运行：

    1. **``DynamicGuardSelector``** —— 按 YAML 配置 ``search_types`` 的顺序，
       选择当前可见的最高优先级地标，用对应的 ``TrackGoal`` / ``TrackCircle``
       持续跟踪头部朝向。
    2. **``Wait(stare_duration)``** —— 计时器。

    当 ``Wait`` 超时成功后，Parallel 所有子节点均成功 → 自身 SUCCESS。
    凝视期间若地标短暂丢失（< 2s），``GoalSeen``/``CircleSeen`` 的滞后
    特性会继续返回 True，保持跟踪。

    参数从 ``bb.param`` 读取，最终由 YAML ``dbehavior.landmark.*`` 控制。
    """

    def __init__(self, bb):
        pitch = getattr(bb.param, 'landmark_search_pitch', 10)
        duration = getattr(bb.param, 'landmark_stare_duration', 5.0)
        landmark_types = getattr(bb.param, 'landmark_search_types', ['goal'])

        tracker_children = []
        for lt in landmark_types:
            if lt == 'goal':
                tracker_children.append((TrackGoal(bb), GoalSeen()))
            elif lt == 'circle':
                tracker_children.append((TrackCircle(bb), CircleSeen()))
        # 兜底：没有地标可见时保持最后一个已知 pitch
        tracker_children.append((Do(bb, cmd='look', pitch=pitch, yaw=0), None))

        tracker = DynamicGuardSelector(tracker_children)
        super(StareAtLandmark, self).__init__(tracker, Wait(duration))


class FindLandmark(DynamicGuardSelector):
    """找地标行为树分支。

    **行为**：原地转圈扫描四周，寻找 YAML 配置的指定类型地标。

    **内部结构**：

    - **优先级 1**：如果当前可见任何配置的地标 → ``StareAtLandmark``
      （对准地标凝视 ``stare_duration`` 秒）→ ``SUCCESS``
    - **优先级 2**（兜底）：转圈扫描 ``Sequence``，依次经过 3 个停止点
      （0° / 120° / 240°），每个停止点用 ``Parallel`` 保持 ``crouch`` +
      固定 ``look_at`` + ``Wait(wait_duration)``。

    **动态切换**：``DynamicGuardSelector`` 每 tick 重新评估 guard，
    因此转圈中途一旦地标入视野，会自动中断旋转切换到凝视。

    **YAML 配置**（``dbehavior.landmark.*``）：

    ===================  =========  ====================
    参数                  默认值      说明
    ===================  =========  ====================
    ``search_types``     ``["goal", "circle"]``  要搜索的地标类型列表
    ``search_pitch``     ``10``      停止点时头部 pitch 角度（度）
    ``wait_duration``    ``1.0``     每个停止点站立等待时长（秒）
    ``stare_duration``   ``5.0``     发现地标后凝视时长（秒）
    ===================  =========  ====================
    """

    def __init__(self, bb):
        pitch = getattr(bb.param, 'landmark_search_pitch', 10)
        wait_duration = getattr(bb.param, 'landmark_wait_duration', 1.0)

        children = [
            # 优先级 1：地标已可见 → 直接凝视
            (StareAtLandmark(bb), LandmarkSeen()),

            # 优先级 2：转圈扫描（兜底）
            (Sequence(
                # 停止点 1：初始朝向，站立扫视
                Parallel(
                    Wait(wait_duration),
                    Do(bb, cmd='crouch'),
                    Do(bb, cmd='look', pitch=pitch, yaw=0),
                ),
                # 转到停止点 2（+120°）
                TurnAround(bb, target_angle=120),
                Parallel(
                    Wait(wait_duration),
                    Do(bb, cmd='crouch'),
                    Do(bb, cmd='look', pitch=pitch, yaw=0),
                ),
                # 转到停止点 3（+240°）
                TurnAround(bb, target_angle=120),
                Parallel(
                    Wait(wait_duration),
                    Do(bb, cmd='crouch'),
                    Do(bb, cmd='look', pitch=pitch, yaw=0),
                ),
            ), None),  # guard=None → 始终匹配的兜底
        ]

        super(FindLandmark, self).__init__(children)

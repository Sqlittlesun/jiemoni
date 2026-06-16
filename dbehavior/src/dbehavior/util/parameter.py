from __future__ import annotations

from numbers import Number
from typing import Any, Dict, Optional

import rospy
from dbehavior.util import VecPos
from dmsgs.msg import BehaviorInfo


class Parameter:
    """
    All parameters from ROS param sever.
    """

    def __init__(self) -> None:
        # Debug: check raw role param values before anything
        try:
            _private_role = rospy.get_param('~role')
        except KeyError:
            _private_role = '<NOT SET>'
        try:
            _global_role = rospy.get_param('/ZJUDancer/Role')
        except KeyError:
            _global_role = '<NOT SET>'
        rospy.logerr('RAW PARAM CHECK: ~role = "{}"  /ZJUDancer/Role = "{}"'.format(
            _private_role, _global_role))
        self.update()

    def update(self) -> None:
        # global parameters
        self.get_param('robot_id', '~RobotId')
        self.get_param('attack_right', '/ZJUDancer/AttackRight')
        self.get_param('use_dribble', '/ZJUDancer/AlongGrass')
        self.get_param('simulation', '/ZJUDancer/Simulation')
        self.get_param('team_number', '/ZJUDancer/TeamNumber')

        # behavior parameters
        self.get_param('role', '~role')
        self.static_role = self.role
        self.get_param('print_routes', '~dbehavior/debug/print_routes')
        self.get_param('print_status', '~dbehavior/debug/print_status')
        self.get_param('debug_tui', '~dbehavior/debug/tui')
        self.get_param('debug_tui_refresh_hz', '~dbehavior/debug/tui_refresh_hz')
        self.get_param('debug_tui_max_events', '~dbehavior/debug/tui_max_events')
        self.get_param('debug_tui_redirect_stdio', '~dbehavior/debug/tui_redirect_stdio')
        self.get_param('debug_tui_alt_screen', '~dbehavior/debug/tui_alt_screen')
        self.get_param('debug_tui_route_rows', '~dbehavior/debug/tui_route_rows')
        self.get_param('debug_tui_event_rows', '~dbehavior/debug/tui_event_rows')
        self.get_param('debug_tui_mode', '~dbehavior/debug/tui_mode')
        self.get_param('debug_tui_ipc_host', '~dbehavior/debug/tui_ipc_host')
        self.get_param('debug_tui_ipc_port', '~dbehavior/debug/tui_ipc_port')

        setattr(self, 'motion_init_time', 3.0)
        # # motion parameters
        # self.get_param(
        #     'motion_init_time',
        #     '/dmotion_{}/dmotion/state/imu_prepare_time'.format(self.robot_id),
        #     '/dmotion_{}/dmotion/hardware/imu_prepare_time'.format(
        #         self.robot_id))

        # Constants
        # robot
        self.get_param('num_player', '~dbehavior/robot/num_player')
        self.get_param('max_pitch', '~dbehavior/robot/max_pitch')
        self.get_param('min_pitch', '~dbehavior/robot/min_pitch')
        self.get_param('max_yaw', '~dbehavior/robot/max_yaw')
        self.get_param('walk_speed', '~dbehavior/robot/walk_speed')
        self.get_param('turn_speed', '~dbehavior/robot/turn_speed')
        self.walk_speed = self.coerce_number(getattr(self, 'walk_speed', 1.0), default=1.0)
        self.turn_speed = self.coerce_number(getattr(self, 'turn_speed', 1.0), default=1.0)
        # field geometry in cm, refer to RoboCup Humanoid Rules
        self.get_param('field_length', '~dbehavior/geometry/field_length')
        self.get_param('field_width', '~dbehavior/geometry/field_width')
        self.get_param('goal_depth', '~dbehavior/geometry/goal_depth')
        self.get_param('goal_width', '~dbehavior/geometry/goal_width')
        self.get_param('goal_height', '~dbehavior/geometry/goal_height')
        self.get_param('goal_area_length',
                       '~dbehavior/geometry/goal_area_length')
        self.get_param('goal_area_width', '~dbehavior/geometry/goal_area_width')
        self.get_param('penalty_mark_distance',
                       '~dbehavior/geometry/penalty_mark_distance')
        self.get_param('center_circle_diameter',
                       '~dbehavior/geometry/center_circle_diameter')
        self.get_param('border_strip_width',
                       '~dbehavior/geometry/border_strip_width')
        self.get_param('line_width', '~dbehavior/geometry/line_width')
        self.whole_width = self.field_length + self.border_strip_width * 2
        self.whole_height = self.field_width + self.border_strip_width * 2
        # landmark params
        self.get_param('landmark_search_types',
                       '~dbehavior/landmark/search_types')
        self.get_param('landmark_search_pitch',
                       '~dbehavior/landmark/search_pitch')
        self.get_param('landmark_wait_duration',
                       '~dbehavior/landmark/wait_duration')
        self.get_param('landmark_stare_duration',
                       '~dbehavior/landmark/stare_duration')
        # team info
        self.get_param('teaminfo_outdated', '~dbehavior/team/teaminfo_outdated')
        self.get_param('ball_share_enabled',
                       '~dbehavior/team/ball_share_enabled')
        self.get_param('pace','~dbehavior/team/pace')
        # 是否在初始入场到位后切换到角色分配的 init_pos
        self.get_param('use_role_init_pos',
                       '~dbehavior/use_role_init_pos')
        # 进球重定位开关
        self.get_param('use_goal_relocalize',
                       '~dbehavior/use_goal_relocalize')
        # 动态角色分配相关参数：
        # - striker_strategy: 选择 striker 的评估方式
        # - ball_close_dist / face_ball_tolerance / face_goal_tolerance:
        #   用于 ball-time 近似耗时模型
        self.get_param('dynamic_role_striker_strategy',
                       '~dbehavior/dynamic_role/striker_strategy')
        self.get_param('dynamic_role_ball_close_dist',
                       '~dbehavior/dynamic_role/ball_close_dist')
        self.get_param('dynamic_role_face_ball_tolerance',
                       '~dbehavior/dynamic_role/face_ball_tolerance')
        self.get_param('dynamic_role_face_goal_tolerance',
                       '~dbehavior/dynamic_role/face_goal_tolerance')
        self.get_param('dynamic_role_fixed_id_map',
                       '~dbehavior/dynamic_role/fixed_id_map')
        self.dynamic_role_striker_strategy = getattr(
            self, 'dynamic_role_striker_strategy', 'ball-time')
        self.dynamic_role_fixed_id_map = getattr(
            self, 'dynamic_role_fixed_id_map',
            {'1': 'striker', '2': 'shadow_striker', '3': 'defender', '4': 'goalkeeper'})
        # 这些参数最终都要参与数值计算，因此在这里统一做一次字符串到数字的转换。
        self.dynamic_role_ball_close_dist = self.coerce_number(
            getattr(self, 'dynamic_role_ball_close_dist', 60.0), default=60.0)
        self.dynamic_role_face_ball_tolerance = self.coerce_number(
            getattr(self, 'dynamic_role_face_ball_tolerance', 20.0), default=20.0)
        self.dynamic_role_face_goal_tolerance = self.coerce_number(
            getattr(self, 'dynamic_role_face_goal_tolerance', 10.0), default=10.0)
        self.dynamic_role_striker_switch_margin = self.coerce_number(
            rospy.get_param('~dbehavior/dynamic_role/striker_switch_margin', 0.5),
            default=0.5)
        self.dynamic_role_striker_switch_ratio = self.coerce_number(
            rospy.get_param('~dbehavior/dynamic_role/striker_switch_ratio', 0.2),
            default=0.2)

        # Static role remains as compatibility fallback for behavior selection
        # and parameter lookup when dynamic role has not been assigned yet.
        self.pos_role = self.normalize_role_name(self.role)

        # Startup positions are now keyed by robot id. When unavailable, fall
        # back to the historical role-based fields and log loudly for debug.
        self.start_pos = self.get_startup_vecpos(
            self.robot_id,
            'start_pos',
            fallback_role=self.pos_role)
        self.startup_init_pos = self.get_startup_vecpos(
            self.robot_id,
            'init_pos',
            fallback_role=self.pos_role)
        self.startup_reset_mode = self.get_startup_param(
            self.robot_id,
            'reset_mode',
            default=self.default_reset_mode_for_role(self.pos_role))

        # Legacy attributes are kept for compatibility with older call sites.
        self.init_pos = self.get_role_vecpos(self.pos_role, 'init_pos')
        self.patrol_pos_a = self.get_role_vecpos(self.pos_role, 'patrol_pos_a')
        self.patrol_pos_b = self.get_role_vecpos(self.pos_role, 'patrol_pos_b')
        self.team_radius = self.get_role_param(self.pos_role, 'team_radius')
        if self.pos_role in ['striker', 'shadow_striker']:
            self.kickoff_pos = self.get_role_vecpos(self.pos_role, 'kickoff_pos')
        elif self.pos_role == 'defender':
            self.defend_radius = self.get_role_param(self.pos_role, 'defend_radius')

    @staticmethod
    def normalize_role_name(role_name: str) -> str:
        pos_role = str(role_name).lower()
        pos_role = pos_role.replace('gc', '').replace('fake', '').replace(
            'test', '')
        if pos_role not in ['striker', 'defender', 'shadow_striker', 'goalkeeper']:
            return 'others'
        return pos_role

    @staticmethod
    def default_reset_mode_for_role(role_name: str) -> str:
        if role_name in ['shadow_striker', 'defender']:
            return 'touch_line'
        return 'point'

    ROLE_NAME_ENUM_MAP: Dict[str, int] = {
        'striker': BehaviorInfo.ROLE_STRIKER,
        'shadow_striker': BehaviorInfo.ROLE_SHADOW_STRIKER,
        'defender': BehaviorInfo.ROLE_DEFENDER,
        'goalkeeper': BehaviorInfo.ROLE_GOALIE,
        'others': BehaviorInfo.ROLE_OTHER,
    }

    @staticmethod
    def role_enum_to_name(role_enum: int) -> str:
        mapping = {
            1: 'striker',
            2: 'defender',
            3: 'shadow_striker',
            4: 'goalkeeper',
            5: 'others',
        }
        return mapping.get(role_enum, 'others')

    @staticmethod
    def role_name_to_enum(role_name: str) -> int:
        return Parameter.ROLE_NAME_ENUM_MAP.get(
            role_name.strip().lower(), BehaviorInfo.ROLE_OTHER)

    def role_name_to_startup_fallback_key(self, role_name: str) -> Optional[str]:
        fallback = {
            'striker': 'robot_1',
            'shadow_striker': 'robot_2',
            'defender': 'robot_3',
            'goalkeeper': 'robot_4',
        }
        return fallback.get(role_name, None)

    def get_startup_vecpos(
        self,
        robot_id: int,
        key: str,
        fallback_role: Optional[str] = None,
    ) -> VecPos:
        startup_key = 'robot_{}'.format(robot_id)
        path = '~dbehavior/startup/{}/{}'.format(startup_key, key)
        vec = self.get_vecpos_value(path)
        if vec is not None:
            return vec

        if fallback_role is not None:
            rospy.logerr(
                'FALLBACK startup vecpos {} missing at {}. Falling back to role "{}".'.format(
                    key, path, fallback_role))
            fallback = self.get_role_vecpos(fallback_role, key)
            if fallback is not None:
                return fallback

        rospy.logerr(
            'FALLBACK startup vecpos {} ultimately defaulting to origin for robot {}.'.format(
                key, robot_id))
        return VecPos()

    def get_startup_param(
        self,
        robot_id: int,
        key: str,
        default: Optional[Any] = None,
    ) -> Any:
        startup_key = 'robot_{}'.format(robot_id)
        path = '~dbehavior/startup/{}/{}'.format(startup_key, key)
        try:
            return rospy.get_param(path)
        except KeyError:
            if path.startswith('~dbehavior/'):
                global_path = '/dbehavior/' + path[len('~dbehavior/'):]
                try:
                    rospy.logerr(
                        'FALLBACK startup param {} missing at {}. Using {}.'.format(
                            key, path, global_path))
                    return rospy.get_param(global_path)
                except KeyError:
                    pass
            rospy.logerr(
                'FALLBACK startup param {} missing for robot {}. Using default "{}".'.format(
                    key, robot_id, default))
            return default

    def get_role_param(
        self,
        role_name: str,
        key: str,
        default: Optional[Any] = None,
    ) -> Any:
        role_name = self.normalize_role_name(role_name)
        path = '~dbehavior/role/{}/{}'.format(role_name, key)
        try:
            return rospy.get_param(path)
        except KeyError:
            global_path = '/dbehavior/role/{}/{}'.format(role_name, key)
            try:
                rospy.logerr(
                    'FALLBACK role param {} missing at {}. Using {}.'.format(
                        key, path, global_path))
                return rospy.get_param(global_path)
            except KeyError:
                rospy.logerr(
                    'FALLBACK role param {} missing for role "{}". Using default "{}".'.format(
                        key, role_name, default))
                return default

    def get_role_vecpos(
        self,
        role_name: str,
        key: str,
        default: Optional[VecPos] = None,
    ) -> VecPos:
        role_name = self.normalize_role_name(role_name)
        path = '~dbehavior/role/{}/{}'.format(role_name, key)
        vec = self.get_vecpos_value(path)
        if vec is not None:
            return vec

        global_path = '/dbehavior/role/{}/{}'.format(role_name, key)
        vec = self.get_vecpos_value(global_path)
        if vec is not None:
            rospy.logerr(
                'FALLBACK role vecpos {} missing at {}. Using {}.'.format(
                    key, path, global_path))
            return vec

        if default is not None:
            rospy.logerr(
                'FALLBACK role vecpos {} missing for role "{}". Using provided default {}.'.format(
                    key, role_name, default))
            return default.copy() if hasattr(default, 'copy') else default

        rospy.logerr(
            'FALLBACK role vecpos {} missing for role "{}". Using origin.'.format(
                key, role_name))
        return VecPos()

    def get_param(self, name: str, path: str, bak_path: Optional[str] = None) -> None:
        try:
            setattr(self, name, rospy.get_param(path))
        except KeyError:
            # Fallback: support both private "~dbehavior/..." and global "/dbehavior/..."
            if path.startswith('~dbehavior/'):
                global_path = '/dbehavior/' + path[len('~dbehavior/'):]
                try:
                    setattr(self, name, rospy.get_param(global_path))
                    rospy.logerr(
                        'FALLBACK param {} missing at {}. Using {}.'.format(
                            name, path, global_path))
                    return
                except KeyError:
                    pass
            rospy.logerr('Can not get param {} from {}'.format(name, path))
            if bak_path is not None:
                self.get_param(name, bak_path)

    @staticmethod
    def coerce_number(value: Any, default: float = 0.0) -> float:
        # 兼容 yaml 里既可能直接写数字，也可能写表达式字符串的历史配置风格。
        if isinstance(value, Number):
            return float(value)
        if isinstance(value, str):
            text = value.strip()
            try:
                return float(text)
            except ValueError:
                try:
                    return float(eval(text, {"__builtins__": {}}, {}))
                except Exception:
                    rospy.logerr(
                        'Can not parse numeric param value "{}". Using default {}.'.format(
                            value, default))
                    return float(default)
        rospy.logerr(
            'Can not coerce param value "{}" ({}) to float. Using default {}.'.format(
                value, type(value).__name__, default))
        return float(default)

    def get_vecpos(self, name: str, path: str) -> None:
        vec = self.get_vecpos_value(path)
        if vec is not None:
            setattr(self, name, vec)
        else:
            rospy.logerr('Can not get param {} from {}'.format(name, path))

    def get_vecpos_value(self, path: str) -> Optional[VecPos]:
        try:
            vec = rospy.get_param(path)
            if len(vec) not in [2, 3]:
                rospy.logerr('Can not convert param {} to VecPos'.format(path))
                return None
            return VecPos.from_list(vec)
        except KeyError:
            return None

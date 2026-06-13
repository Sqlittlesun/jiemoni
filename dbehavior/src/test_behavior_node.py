#!/usr/bin/env python3
import rospy

from dbehavior.core import DBlackboard
from dbehavior.btree.branch import Sequence


def print_status(bb):
    if not bb.param.print_status:
        return
    rospy.loginfo(
        'robot (%.2f, %.2f, %.2f), ball_field(%.2f, %.2f, %.2f), see_ball=%s',
        bb.vision_info.robot_pos.x,
        bb.vision_info.robot_pos.y,
        bb.vision_info.robot_pos.z,
        bb.vision_info.ball_field.x,
        bb.vision_info.ball_field.y,
        bb.vision_info.ball_field.z,
        bb.vision_info.see_ball,
    )


class TestBehaviorTree(Sequence):
    """
    Wrapper that plugs a single node/subtree into a behavior tree root.
    """

    def __init__(self, node):
        super(TestBehaviorTree, self).__init__(node)


def build_node(bb, mode):
    # Import skills lazily so ROS params are available after init_node.
    from dbehavior.skill import (TrackBall, ScanFieldDown, SeekBall, FindBall,
                                 FindLastBall, NearbySearchPattern)

    mode = str(mode).strip().lower()
    if mode == 'track_ball':
        return TrackBall(bb)
    if mode == 'scan_down':
        return ScanFieldDown(bb)
    if mode == 'find_ball':
        return FindBall(bb, look_down=True)
    if mode == 'find_last_ball':
        return FindLastBall(bb)
    if mode == 'seek_ball':
        return SeekBall(bb)
    if mode == 'nearby_search_pattern':
        return NearbySearchPattern(bb)
    raise ValueError('Unsupported test mode: {}'.format(mode))


if __name__ == '__main__':
    rospy.init_node('test_behavior_node', log_level=rospy.INFO)
    rate_hz = rospy.get_param('~rate_hz', 30)
    test_mode = rospy.get_param('~test_mode', 'seek_ball')
    rate = rospy.Rate(rate_hz)

    bb = DBlackboard()
    bb.print_information()
    rospy.logwarn('[test_behavior_node] mode=%s rate=%sHz', test_mode, rate_hz)

    try:
        node = build_node(bb, test_mode)
    except ValueError as e:
        rospy.logerr(str(e))
        rospy.signal_shutdown(str(e))
        raise SystemExit(1)

    behavior = TestBehaviorTree(node)

    while not rospy.is_shutdown():
        if not bb.lower_board_lost:
            print_status(bb)
            bb.reset()
            behavior.step()
            bb.publish()
        rate.sleep()

from __future__ import annotations

import logging
import sys
import time
import types
from dataclasses import dataclass
from typing import Any, Callable, Dict, Optional

from . import messages


_PARAMS: Dict[str, Any] = {}
_PUBLISHED: Dict[str, list] = {}
_SERVICE_CALLS: Dict[str, list["ServiceCall"]] = {}
_SHUTDOWN = False


@dataclass
class ServiceCall:
    name: str
    srv_type: Any
    args: tuple[Any, ...]
    kwargs: dict[str, Any]
    timestamp: messages.SimTime


def _normalize_param_path(path: str) -> str:
    if path.startswith("~"):
        return path
    return path


class _Rate:
    def __init__(self, hz: float) -> None:
        self.delay = 1.0 / float(hz) if hz else 0.0

    def sleep(self) -> None:
        if self.delay > 0:
            time.sleep(self.delay)


class _Publisher:
    def __init__(self, topic: str, msg_type: Any = None, queue_size: int = 1) -> None:
        self.topic = topic
        self.msg_type = msg_type
        self.queue_size = queue_size
        _PUBLISHED.setdefault(topic, [])

    def publish(self, msg: Any) -> None:
        _PUBLISHED.setdefault(self.topic, []).append(msg)


class _Subscriber:
    def __init__(self, topic: str, msg_type: Any, callback: Callable[[Any], None]) -> None:
        self.topic = topic
        self.msg_type = msg_type
        self.callback = callback


class _String:
    def __init__(self, data: str = "") -> None:
        self.data = data


class _Joy:
    def __init__(self) -> None:
        self.buttons = []
        self.axes = []


class _ServiceProxy:
    def __init__(self, name: str, srv_type: Any) -> None:
        self.name = name
        self.srv_type = srv_type

    def __call__(self, *args: Any, **kwargs: Any) -> None:
        call = ServiceCall(
            name=self.name,
            srv_type=self.srv_type,
            args=tuple(args),
            kwargs=dict(kwargs),
            timestamp=messages.SimTime.now(),
        )
        _SERVICE_CALLS.setdefault(self.name, []).append(call)
        return None


def set_param(path: str, value: Any) -> None:
    _PARAMS[_normalize_param_path(path)] = value


def get_param(path: str, default: Any = None) -> Any:
    key = _normalize_param_path(path)
    if key in _PARAMS:
        return _PARAMS[key]
    if default is not None:
        return default
    raise KeyError(path)


def has_param(path: str) -> bool:
    return _normalize_param_path(path) in _PARAMS


def delete_param(path: str) -> None:
    _PARAMS.pop(_normalize_param_path(path), None)


def reset_shim() -> None:
    _PARAMS.clear()
    _PUBLISHED.clear()
    _SERVICE_CALLS.clear()


def get_published(topic: str) -> list:
    return _PUBLISHED.setdefault(topic, [])


def get_service_calls(name: Optional[str] = None) -> list[ServiceCall]:
    if name is not None:
        return list(_SERVICE_CALLS.get(name, []))
    calls: list[ServiceCall] = []
    for topic_calls in _SERVICE_CALLS.values():
        calls.extend(topic_calls)
    return calls


def _log(level: int, msg: str, *args: Any) -> None:
    logging.getLogger("ros_shim").log(level, msg, *args)


def _log_throttle(level: int, _period: float, msg: str, *args: Any) -> None:
    _log(level, msg, *args)


def _make_rospy_module() -> types.ModuleType:
    rospy = types.ModuleType("rospy")
    rospy.init_node = lambda *args, **kwargs: None
    rospy.is_shutdown = lambda: _SHUTDOWN
    rospy.Rate = _Rate
    rospy.Publisher = _Publisher
    rospy.Subscriber = _Subscriber
    rospy.ServiceProxy = _ServiceProxy
    rospy.ServiceException = RuntimeError
    rospy.wait_for_service = lambda *args, **kwargs: None
    rospy.get_param = get_param
    rospy.set_param = set_param
    rospy.has_param = has_param
    rospy.delete_param = delete_param
    rospy.Time = messages.SimTime
    rospy.Duration = messages.SimDuration
    rospy.INFO = logging.INFO
    rospy.loginfo = lambda msg, *args: _log(logging.INFO, msg, *args)
    rospy.logwarn = lambda msg, *args: _log(logging.WARNING, msg, *args)
    rospy.logerr = lambda msg, *args: _log(logging.ERROR, msg, *args)
    rospy.logfatal = lambda msg, *args: _log(logging.CRITICAL, msg, *args)
    rospy.loginfo_throttle = lambda period, msg, *args: _log_throttle(logging.INFO, period, msg, *args)
    rospy.logwarn_throttle = lambda period, msg, *args: _log_throttle(logging.WARNING, period, msg, *args)
    rospy.logerr_throttle = lambda period, msg, *args: _log_throttle(logging.ERROR, period, msg, *args)
    return rospy


def _make_msg_module(name: str, mapping: Dict[str, Any]) -> types.ModuleType:
    module = types.ModuleType(name)
    for attr, value in mapping.items():
        setattr(module, attr, value)
    return module


def _make_srv_module() -> types.ModuleType:
    module = types.ModuleType("dmsgs.srv")
    for name in [
        "ToggleAMCL",
        "ResetParticlePoint",
        "ResetParticleLeftTouch",
        "ResetParticleRightTouch",
        "ResetParticleTouchLine",
        "SetInitOrientation",
    ]:
        setattr(module, name, type(name, (), {}))
    module.ResetParticleTouchLineRequest = type(
        "ResetParticleTouchLineRequest",
        (),
        {
            "TOUCH_LINE_LEFT_TOP": 0,
            "TOUCH_LINE_LEFT_BOTTOM": 1,
            "TOUCH_LINE_RIGHT_TOP": 2,
            "TOUCH_LINE_RIGHT_BOTTOM": 3,
        },
    )
    return module


def install_ros_shim(params: Optional[Dict[str, Any]] = None) -> None:
    """Install importable ROS-style modules into ``sys.modules``."""
    if params:
        for key, value in params.items():
            set_param(key, value)

    sys.modules["rospy"] = _make_rospy_module()

    dmsgs = types.ModuleType("dmsgs")
    dmsgs_msg = _make_msg_module(
        "dmsgs.msg",
        {
            "ActionCommand": messages.ActionCommand,
            "BehaviorInfo": messages.BehaviorInfo,
            "BodyCommand": messages.BodyCommand,
            "FieldFeature": messages.FieldFeature,
            "GCInfo": messages.GCInfo,
            "HeadCommand": messages.HeadCommand,
            "Joy": messages.Joy,
            "Line": messages.Line,
            "MotionInfo": messages.MotionInfo,
            "ParticleMsg": messages.ParticleMsg,
            "PlannerInfo": messages.PlannerInfo,
            "TeamInfo": messages.TeamInfo,
            "VisionInfo": messages.VisionInfo,
        },
    )
    dmsgs_srv = _make_srv_module()
    dmsgs.msg = dmsgs_msg
    dmsgs.srv = dmsgs_srv
    sys.modules["dmsgs"] = dmsgs
    sys.modules["dmsgs.msg"] = dmsgs_msg
    sys.modules["dmsgs.srv"] = dmsgs_srv

    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = _make_msg_module("geometry_msgs.msg", {"Vector3": messages.Vector3})
    geometry_msgs.msg = geometry_msgs_msg
    sys.modules["geometry_msgs"] = geometry_msgs
    sys.modules["geometry_msgs.msg"] = geometry_msgs_msg

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = _make_msg_module("std_msgs.msg", {"String": _String, "Header": messages.Header})
    std_msgs.msg = std_msgs_msg
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = std_msgs_msg

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = _make_msg_module("sensor_msgs.msg", {"Joy": _Joy})
    sensor_msgs.msg = sensor_msgs_msg
    sys.modules["sensor_msgs"] = sensor_msgs
    sys.modules["sensor_msgs.msg"] = sensor_msgs_msg

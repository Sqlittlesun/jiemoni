# SPDX-FileCopyrightText: Copyright (c) MOS-Brain Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Minimal rospy compatibility shim.

Allows the MOS dbehavior source files to keep their ``import rospy`` and
``rospy.log*`` calls while running without a real ROS installation.

Usage (in entry point, before any dbehavior imports)::

    import sys
    from dbehavior._ros_compat import install_rospy_shim
    install_rospy_shim()
"""

from __future__ import annotations

import logging
import time
from typing import Any

_log = logging.getLogger("dbehavior.rospy")


class _RospyTime:
    """Minimal rospy.Time stand-in."""

    def __init__(self, secs: float = 0.0):
        self._secs = secs

    @staticmethod
    def now() -> _RospyTime:
        return _RospyTime(time.time())

    def to_sec(self) -> float:
        return self._secs

    def to_time(self) -> float:
        return self._secs


class _RospyRate:
    """rospy.Rate stand-in (sleeps via time.sleep)."""

    def __init__(self, hz: float):
        self._period = 1.0 / max(float(hz), 0.001)

    def sleep(self) -> None:
        time.sleep(self._period)


class _FakeRospy:
    """Module-level replacement for ``rospy``."""

    Time = _RospyTime
    Rate = _RospyRate

    # ── logging ────────────────────────────────────────────

    @staticmethod
    def loginfo(msg: str, *args, **kwargs):
        _log.info(msg, *args, **kwargs)

    @staticmethod
    def loginfo_throttle(period: float, msg: str, *args, **kwargs):
        _log.info(msg, *args, **kwargs)

    @staticmethod
    def logwarn(msg: str, *args, **kwargs):
        _log.warning(msg, *args, **kwargs)

    @staticmethod
    def logerr(msg: str, *args, **kwargs):
        # MOS codebase uses logerr for status messages, not true errors.
        # Map to WARNING to avoid flooding stderr with false alarms.
        _log.warning(msg, *args, **kwargs)

    @staticmethod
    def logerr_throttle(period: float, msg: str, *args, **kwargs):
        _log.warning(msg, *args, **kwargs)

    @staticmethod
    def logdebug(msg: str, *args, **kwargs):
        _log.debug(msg, *args, **kwargs)

    @staticmethod
    def logfatal(msg: str, *args, **kwargs):
        _log.critical(msg, *args, **kwargs)

    # ── parameters (no-op — real params come from dbehavior.params) ──

    @staticmethod
    def get_param(name: str, default: Any = None) -> Any:
        _log.warning(f"rospy.get_param({name!r}) called — using default={default!r}")
        return default

    @staticmethod
    def has_param(name: str) -> bool:
        return False

    # ── services (no-op in sim) ────────────────────────────

    @staticmethod
    def wait_for_service(name: str, timeout: float = 0.0):
        _log.debug(f"rospy.wait_for_service({name!r}) — skipped in sim")

    class ServiceProxy:
        def __init__(self, name: str, service_class: Any):
            self._name = name

        def __call__(self, *args, **kwargs):
            _log.debug(f"rospy.ServiceProxy({self._name!r}) called — skipped in sim")
            return True

    class ServiceException(Exception):
        pass

    # ── subscriber / publisher stubs ───────────────────────

    class Subscriber:
        """No-op subscriber — real injection done via DBlackboard setters."""

        def __init__(self, name: str, data_class: Any, callback: Any,
                     *args, **kwargs):
            self._name = name
            _log.debug(f"rospy.Subscriber({name!r}) created (no-op)")

        def unregister(self):
            pass

    class Publisher:
        """No-op publisher — real output via DBlackboard callbacks."""

        def __init__(self, name: str, data_class: Any, *args, **kwargs):
            self._name = name
            _log.debug(f"rospy.Publisher({name!r}) created (no-op)")

        def publish(self, msg: Any):
            _log.debug(f"rospy.Publisher({self._name!r}).publish() — skipped")

    # ── init_node stub ─────────────────────────────────────

    @staticmethod
    def init_node(name: str, *args, **kwargs):
        _log.info(f"rospy.init_node({name!r}) — skipped in sim")

    @staticmethod
    def is_shutdown() -> bool:
        return False

    @staticmethod
    def spin():
        pass

    @staticmethod
    def on_shutdown(callback):
        pass


# ── dmsgs package shim ─────────────────────────────────────
# Redirects `from dmsgs.msg import BodyCommand` → `from dbehavior.messages import BodyCommand`

class _DmsgsMsgModule:
    """Drop-in replacement for dmsgs.msg — delegates to dbehavior.messages."""
    def __getattr__(self, name: str):
        import dbehavior.messages as _m
        return getattr(_m, name)

class _DmsgsSrvModule:
    """Stub for dmsgs.srv — all service types are unused in sim."""
    def __getattr__(self, name: str):
        # Return a dummy type for any service request/response
        return type(name, (), {})

class _DmsgsModule:
    msg = _DmsgsMsgModule()
    srv = _DmsgsSrvModule()

# ── geometry_msgs / sensor_msgs / std_msgs stubs ────────────

class _GeometryMsgsMsgModule:
    class Vector3:
        def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
            self.x = x
            self.y = y
            self.z = z

class _GeometryMsgsModule:
    msg = _GeometryMsgsMsgModule()

class _SensorMsgsMsgModule:
    class Joy:
        def __init__(self):
            self.buttons = [0] * 12
            self.axes = [0.0] * 8

class _StdMsgsMsgModule:
    class String:
        def __init__(self, data: str = ""):
            self.data = data


def install_rospy_shim():
    """Insert fake rospy + dmsgs modules into sys.modules.

    Call this BEFORE importing any dbehavior modules.
    """
    import sys
    sys.modules["rospy"] = _FakeRospy()  # type: ignore[assignment]
    sys.modules["dmsgs"] = _DmsgsModule()
    sys.modules["dmsgs.msg"] = _DmsgsMsgModule()
    sys.modules["dmsgs.srv"] = _DmsgsSrvModule()
    sys.modules["geometry_msgs"] = _GeometryMsgsModule()
    sys.modules["geometry_msgs.msg"] = _GeometryMsgsMsgModule()
    sys.modules["sensor_msgs"] = _SensorMsgsMsgModule()
    sys.modules["sensor_msgs.msg"] = _SensorMsgsMsgModule()
    sys.modules["std_msgs"] = _StdMsgsMsgModule()
    sys.modules["std_msgs.msg"] = _StdMsgsMsgModule()

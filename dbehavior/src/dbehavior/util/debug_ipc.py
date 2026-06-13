import builtins
import io
import json
import socket
import sys
from datetime import datetime


class _BusStream(io.TextIOBase):
    def __init__(self, sender, channel):
        self._sender = sender
        self._channel = channel

    def writable(self):
        return True

    def write(self, s):
        if not s:
            return 0
        self._sender.push_text(s, channel=self._channel)
        return len(s)

    def flush(self):
        return


class DebugBusSender:
    """
    Send debug events/snapshots/routes to an external TUI process by UDP.
    """

    def __init__(self, host="127.0.0.1", port=16661, redirect_stdio=False):
        self.enabled = True
        self.host = host
        self.port = int(port)
        self.redirect_stdio = bool(redirect_stdio)

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._addr = (self.host, self.port)
        self._stream_buffers = {"stdout": "", "stderr": "", "print": "", "text": ""}

        self._orig_print = None
        self._orig_stdout = None
        self._orig_stderr = None
        self._stdout_stream = None
        self._stderr_stream = None

    @staticmethod
    def _now():
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def _send(self, obj):
        try:
            payload = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self._sock.sendto(payload, self._addr)
        except Exception:
            # Debug path only; never break behavior loop.
            return

    def start(self):
        self._install_print_hook()
        if self.redirect_stdio:
            self._install_stdio_redirect()
        self.push_event("INFO", "DebugBusSender enabled {}:{}".format(self.host, self.port))

    def stop(self):
        self.push_event("INFO", "DebugBusSender stopping")
        self._restore_print_hook()
        self._restore_stdio()
        try:
            self._sock.close()
        except Exception:
            pass
        self.enabled = False

    def _install_print_hook(self):
        if self._orig_print is not None:
            return
        self._orig_print = builtins.print

        def _print_proxy(*args, **kwargs):
            sep = kwargs.get("sep", " ")
            end = kwargs.get("end", "\n")
            text = sep.join(str(a) for a in args) + end
            self.push_text(text, channel="print")

        builtins.print = _print_proxy

    def _restore_print_hook(self):
        if self._orig_print is not None:
            builtins.print = self._orig_print
            self._orig_print = None

    def _install_stdio_redirect(self):
        if self._orig_stdout is not None:
            return
        self._orig_stdout = sys.stdout
        self._orig_stderr = sys.stderr
        self._stdout_stream = _BusStream(self, channel="stdout")
        self._stderr_stream = _BusStream(self, channel="stderr")
        sys.stdout = self._stdout_stream
        sys.stderr = self._stderr_stream

    def _restore_stdio(self):
        if self._orig_stdout is not None:
            sys.stdout = self._orig_stdout
            self._orig_stdout = None
        if self._orig_stderr is not None:
            sys.stderr = self._orig_stderr
            self._orig_stderr = None
        self._stdout_stream = None
        self._stderr_stream = None

    def push_event(self, level, message):
        self._send(
            {
                "type": "event",
                "ts": self._now(),
                "level": str(level),
                "message": str(message),
            }
        )

    def push_text(self, text, channel="text"):
        if channel not in self._stream_buffers:
            self._stream_buffers[channel] = ""
        buf = self._stream_buffers[channel] + text
        parts = buf.split("\n")
        self._stream_buffers[channel] = parts[-1]
        for raw in parts[:-1]:
            line = raw.rstrip("\r")
            if not line.strip():
                continue
            self._send(
                {
                    "type": "text",
                    "ts": self._now(),
                    "channel": channel,
                    "line": line,
                }
            )

    def record_route(self, route):
        self._send({"type": "route", "route": route or ""})

    def record_routes(self, routes):
        safe = []
        if isinstance(routes, (list, tuple)):
            safe = [str(r) for r in routes if r]
        self._send({"type": "routes", "routes": safe})

    def set_snapshot(self, **kwargs):
        self._send({"type": "snapshot", "data": kwargs})

    def observe(self, key, value, group="custom"):
        self._send(
            {
                "type": "observe",
                "group": str(group),
                "key": str(key),
                "value": str(value),
                "ts": self._now(),
            }
        )

    def observe_many(self, items, group="custom"):
        if not isinstance(items, dict):
            return
        payload = {str(k): str(v) for k, v in items.items()}
        self._send(
            {
                "type": "observe_many",
                "group": str(group),
                "items": payload,
                "ts": self._now(),
            }
        )

    def refresh(self, force=False):
        # Sender has no local render loop; keep API compatible with DebugTUI.
        return


class DebugBusReceiver:
    def __init__(self, host="127.0.0.1", port=16661, timeout=0.2):
        self.host = host
        self.port = int(port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((self.host, self.port))
        self._sock.settimeout(float(timeout))

    def recv(self):
        try:
            data, _ = self._sock.recvfrom(65535)
        except socket.timeout:
            return None
        except Exception:
            return None
        try:
            return json.loads(data.decode("utf-8"))
        except Exception:
            return None

    def close(self):
        try:
            self._sock.close()
        except Exception:
            pass

# import builtins
# import io
# import json
# import socket
# import sys
# from datetime import datetime


# class _BusStream(io.TextIOBase):
#     def __init__(self, sender, channel):
#         self._sender = sender
#         self._channel = channel

#     def writable(self):
#         return True

#     def write(self, s):
#         if not s:
#             return 0
#         self._sender.push_text(s, channel=self._channel)
#         return len(s)

#     def flush(self):
#         return


# class DebugBusSender:
#     """
#     Send debug events/snapshots/routes to an external TUI process by UDP.
#     """

#     def __init__(self, host="127.0.0.1", port=16661, redirect_stdio=False):
#         self.enabled = True
#         self.host = host
#         self.port = int(port)
#         self.redirect_stdio = bool(redirect_stdio)

#         self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         self._addr = (self.host, self.port)
#         self._stream_buffers = {"stdout": "", "stderr": "", "print": "", "text": ""}

#         self._orig_print = None
#         self._orig_stdout = None
#         self._orig_stderr = None
#         self._stdout_stream = None
#         self._stderr_stream = None

#     @staticmethod
#     def _now():
#         return datetime.now().strftime("%H:%M:%S.%f")[:-3]

#     def _send(self, obj):
#         try:
#             payload = json.dumps(obj, ensure_ascii=False).encode("utf-8")
#             self._sock.sendto(payload, self._addr)
#         except Exception:
#             # Debug path only; never break behavior loop.
#             return

#     def start(self):
#         self._install_print_hook()
#         if self.redirect_stdio:
#             self._install_stdio_redirect()
#         self.push_event("INFO", "DebugBusSender enabled {}:{}".format(self.host, self.port))

#     def stop(self):
#         self.push_event("INFO", "DebugBusSender stopping")
#         self._restore_print_hook()
#         self._restore_stdio()
#         try:
#             self._sock.close()
#         except Exception:
#             pass
#         self.enabled = False

#     def _install_print_hook(self):
#         if self._orig_print is not None:
#             return
#         self._orig_print = builtins.print

#         def _print_proxy(*args, **kwargs):
#             sep = kwargs.get("sep", " ")
#             end = kwargs.get("end", "\n")
#             text = sep.join(str(a) for a in args) + end
#             self.push_text(text, channel="print")

#         builtins.print = _print_proxy

#     def _restore_print_hook(self):
#         if self._orig_print is not None:
#             builtins.print = self._orig_print
#             self._orig_print = None

#     def _install_stdio_redirect(self):
#         if self._orig_stdout is not None:
#             return
#         self._orig_stdout = sys.stdout
#         self._orig_stderr = sys.stderr
#         self._stdout_stream = _BusStream(self, channel="stdout")
#         self._stderr_stream = _BusStream(self, channel="stderr")
#         sys.stdout = self._stdout_stream
#         sys.stderr = self._stderr_stream

#     def _restore_stdio(self):
#         if self._orig_stdout is not None:
#             sys.stdout = self._orig_stdout
#             self._orig_stdout = None
#         if self._orig_stderr is not None:
#             sys.stderr = self._orig_stderr
#             self._orig_stderr = None
#         self._stdout_stream = None
#         self._stderr_stream = None

#     def push_event(self, level, message):
#         self._send(
#             {
#                 "type": "event",
#                 "ts": self._now(),
#                 "level": str(level),
#                 "message": str(message),
#             }
#         )

#     def push_text(self, text, channel="text"):
#         if channel not in self._stream_buffers:
#             self._stream_buffers[channel] = ""
#         buf = self._stream_buffers[channel] + text
#         parts = buf.split("\n")
#         self._stream_buffers[channel] = parts[-1]
#         for raw in parts[:-1]:
#             line = raw.rstrip("\r")
#             if not line.strip():
#                 continue
#             self._send(
#                 {
#                     "type": "text",
#                     "ts": self._now(),
#                     "channel": channel,
#                     "line": line,
#                 }
#             )

#     def record_route(self, route):
#         self._send({"type": "route", "route": route or ""})

#     def record_routes(self, routes):
#         safe = []
#         if isinstance(routes, (list, tuple)):
#             safe = [str(r) for r in routes if r]
#         self._send({"type": "routes", "routes": safe})

#     def set_snapshot(self, **kwargs):
#         self._send({"type": "snapshot", "data": kwargs})

#     def observe(self, key, value, group="custom"):
#         self._send(
#             {
#                 "type": "observe",
#                 "group": str(group),
#                 "key": str(key),
#                 "value": str(value),
#                 "ts": self._now(),
#             }
#         )

#     def observe_many(self, items, group="custom"):
#         if not isinstance(items, dict):
#             return
#         payload = {str(k): str(v) for k, v in items.items()}
#         self._send(
#             {
#                 "type": "observe_many",
#                 "group": str(group),
#                 "items": payload,
#                 "ts": self._now(),
#             }
#         )

#     def refresh(self, force=False):
#         # Sender has no local render loop; keep API compatible with DebugTUI.
#         return


# class DebugBusReceiver:
#     def __init__(self, host="127.0.0.1", port=16661, timeout=0.2):
#         self.host = host
#         self.port = int(port)
#         self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         self._sock.bind((self.host, self.port))
#         self._sock.settimeout(float(timeout))

#     def recv(self):
#         try:
#             data, _ = self._sock.recvfrom(65535)
#         except socket.timeout:
#             return None
#         except Exception:
#             return None
#         try:
#             return json.loads(data.decode("utf-8"))
#         except Exception:
#             return None

#     def close(self):
#         try:
#             self._sock.close()
#         except Exception:
#             pass

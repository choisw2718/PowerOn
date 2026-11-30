"""Loopback control service. PC access is through an SSH local forward."""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import secrets


MAX_BODY = 2048


class ControlHandler(BaseHTTPRequestHandler):
    server_version = "PowerOnPi/1"

    def setup(self):
        super().setup()
        self.connection.settimeout(1.0)

    def log_message(self, *_):
        pass

    def _reply(self, status, value):
        body = json.dumps(value, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _authorized(self):
        supplied = self.headers.get("Authorization", "").encode("utf-8")
        wanted = f"Bearer {self.server.token}".encode("utf-8")
        if not secrets.compare_digest(supplied, wanted):
            self._reply(HTTPStatus.UNAUTHORIZED, {"error": "vehicle credential required"})
            return False
        return True

    def do_GET(self):
        if not self._authorized():
            return
        if self.path != "/v1/status":
            self._reply(HTTPStatus.NOT_FOUND, {"error": "unknown endpoint"})
            return
        result = self.server.controller.status()
        result.update(self.server.telemetry())
        result["backend"] = self.server.backend
        result["autonomy_busy"] = self.server.autonomy is not None and self.server.autonomy.busy()
        self._reply(HTTPStatus.OK, result)

    def do_POST(self):
        if not self._authorized():
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                raise ValueError("invalid request body length")
            data = json.loads(self.rfile.read(length))
            if type(data) is not dict:
                raise ValueError("expected a JSON object")
            result = self._command(data)
        except (KeyError, TypeError, ValueError, UnicodeError):
            self._reply(HTTPStatus.BAD_REQUEST, {"error": "invalid command or argument"})
            return
        except RuntimeError as error:
            self._reply(HTTPStatus.CONFLICT, {"error": str(error)})
            return
        if result is None:
            self._reply(HTTPStatus.NOT_FOUND, {"error": "unknown endpoint"})
            return
        self._reply(HTTPStatus.OK, result)

    def _command(self, data):
        control = self.server.controller
        with control.lock:
            if self.server.stopping.is_set():
                raise RuntimeError("vehicle service is shutting down")
            return self._dispatch(control, data)

    def _dispatch(self, control, data):
        if self.path == "/v1/claim":
            mode = data["mode"]
            if mode in ("lidar", "ir"):
                if self.server.autonomy is None:
                    raise RuntimeError("autonomous sensor worker unavailable")
                self.server.autonomy.check_start(mode)
            owner = control.claim(mode)
            if mode != "manual":
                try:
                    self.server.autonomy.start(mode, owner)
                except BaseException:
                    control.stop("autonomous startup failed", owner=owner)
                    raise
            return {"lease": owner}
        if self.path == "/v1/drive":
            control.drive(data["lease"], data["sequence"], data["speed_mps"], data["steer_deg"])
        elif self.path == "/v1/heartbeat":
            control.heartbeat(data["lease"], data["sequence"])
        elif self.path == "/v1/release":
            control.stop("session released", owner=data["lease"])
        elif self.path == "/v1/stop":
            control.stop()
        else:
            return None
        return {"ok": True}


def make_server(port, token, controller, *, backend, autonomy=None, telemetry=dict):
    from threading import Event

    if not isinstance(token, str) or len(token) < 24 or not token.isascii() or not token.isalnum():
        raise ValueError("use a random ASCII alphanumeric token of at least 24 characters")
    server = ThreadingHTTPServer(("127.0.0.1", port), ControlHandler)
    server.controller = controller
    server.token = token
    server.backend = backend
    server.autonomy = autonomy
    server.telemetry = telemetry
    server.stopping = Event()
    return server

"""HTTP client for the loopback end of the vehicle's SSH tunnel."""

from contextlib import contextmanager, suppress
import json
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


class VehicleClient:
    def __init__(self, port, token):
        self.base = f"http://127.0.0.1:{port}/v1"
        self.token = token

    def request(self, path, data=None):
        body = None if data is None else json.dumps(data, allow_nan=False).encode()
        request = Request(self.base + path, data=body, headers={
            "Authorization": f"Bearer {self.token}", "Content-Type": "application/json",
        })
        try:
            # Claim may perform several bounded serial checks before the lease starts.
            with urlopen(request, timeout=1.0 if path == "/claim" else 0.32) as response:
                return json.load(response)
        except HTTPError as error:
            with error:
                raise RuntimeError(json.load(error).get("error", str(error))) from error
        except (URLError, OSError) as error:
            raise RuntimeError(f"Pi connection failed: {error}") from error

    def status(self):
        return self.request("/status")

    def stop(self):
        return self.request("/stop", {})

    @contextmanager
    def lease(self, mode):
        if mode in ("lidar", "ir"):
            deadline = time.monotonic() + 1.2
            while True:
                state = self.status()
                if state["mode"] is not None or not state.get("autonomy_busy") or time.monotonic() >= deadline:
                    break
                time.sleep(0.04)
        lease = self.request("/claim", {"mode": mode})["lease"]
        command = LeaseClient(self, lease)
        try:
            yield command
        finally:
            with suppress(RuntimeError):
                self.request("/release", {"lease": lease})


class LeaseClient:
    def __init__(self, client, lease):
        self.client = client
        self.lease = lease
        self.sequence = 0

    def _send(self, path, **args):
        self.sequence += 1
        return self.client.request(path, {"lease": self.lease, "sequence": self.sequence, **args})

    def drive(self, speed, steer):
        return self._send("/drive", speed_mps=speed, steer_deg=steer)

    def heartbeat(self):
        return self._send("/heartbeat")

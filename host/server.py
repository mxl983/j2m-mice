"""j2m web page: live sensor readings, manual drive, and the policy autopilot (off until Start).

    python3 host/server.py            # talks to the Pico over USB (auto-detected)
    python3 host/server.py --fake     # synthetic data, no hardware (try it on a laptop)

Open http://<pi-hostname>.local:8080 on the same network.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from autopilot import Autopilot  # noqa: E402
from pico_link import PicoLink  # noqa: E402


def load_config() -> dict:
    cfg = json.loads((HERE / "config.json").read_text())
    local = HERE / "config.local.json"  # your edits (not tracked by git, survives git pull)
    if local.exists():
        for k, v in json.loads(local.read_text()).items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)  # "policy": {...} merges key by key
            else:
                cfg[k] = v
    return cfg


def make_handler(link: PicoLink, cfg: dict, pilot: Autopilot):
    index = (HERE / "static" / "index.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # quiet
            pass

        def _send(self, code: int, body: bytes, ctype: str = "application/json") -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, index, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                pilot.beat()  # the autopilot stops if the page stops polling
                st = link.state.snapshot(cfg)
                st["config"] = {k: cfg[k] for k in ("left_motor", "invert_motor_a", "invert_motor_b",
                                                    "invert_encoder_1", "invert_encoder_2", "left_encoder",
                                                    "encoder_cpr", "wheel_radius_m", "adc_divider", "max_duty",
                                                    "tof_enabled", "policy")}
                st["autopilot"] = pilot.snapshot()
                self._send(200, json.dumps(st).encode())
            else:
                self._send(404, b'{"error":"not found"}')

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
            except (ValueError, json.JSONDecodeError):
                return self._send(400, b'{"error":"bad json"}')
            if self.path == "/api/drive":
                if pilot.running():
                    pilot.stop("manual drive pressed")
                if "raw" in body:  # direct TB6612 channel test, bypasses the left/right mapping
                    a, b = body["raw"]
                    link.set_duty(a, b)
                else:
                    link.drive(body.get("left", 0), body.get("right", 0))
            elif self.path == "/api/stop":
                pilot.stop("stop pressed")
                link.stop()
            elif self.path == "/api/autopilot":
                if body.get("action") == "start":
                    ok, msg = pilot.start(body.get("v_cap", 0.3), body.get("w_cap", 3.0), body.get("seconds", 30),
                                          dry=bool(body.get("dry", False)))
                    return self._send(200 if ok else 409, json.dumps({"ok": ok, "msg": msg}).encode())
                pilot.stop("stop pressed")
            elif self.path == "/api/cmd":
                cmd = {"zero": "Z", "info": "I", "reinit_tof": "T", "diag": "D"}.get(body.get("cmd"))
                if cmd is None:
                    return self._send(400, b'{"error":"unknown cmd"}')
                if cmd in ("T", "D"):
                    pilot.stop(f"{body.get('cmd')} pressed")
                    link.stop()
                link.send(cmd)
            else:
                return self._send(404, b'{"error":"not found"}')
            self._send(200, b'{"ok":true}')

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fake", action="store_true", help="no hardware: synthetic Pico data")
    ap.add_argument("--port", type=int, default=None, help="HTTP port (default from config.json)")
    a = ap.parse_args()
    cfg = load_config()
    link = PicoLink(cfg, fake=a.fake)
    link.start()
    port = a.port or cfg["http_port"]
    pilot = Autopilot(link, cfg)
    srv = ThreadingHTTPServer(("0.0.0.0", port), make_handler(link, cfg, pilot))

    def shutdown(*_):
        pilot.stop("server shutting down")
        link.close()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, shutdown)
    print(f"j2m web: http://0.0.0.0:{port}  ({'fake Pico' if a.fake else 'Pico on USB'})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Start the CEA Studio: cea-studio-server plus a static file server for the Studio UI, both on 127.0.0.1 only.

    python cea_launch.py [--data-dir DIR] [--port N] [--ui-port N] [--check]

Standard library only. It runs the installed (or built) binaries as they are; it adds no transport, authentication or storage of its own.
Bearer tokens are printed to this console (they are credentials: do not share the output). There is no TLS: see docs/DEPLOYMENT.md.
"""
from __future__ import annotations

import argparse
import functools
import http.server
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import urllib.parse
import urllib.request
from pathlib import Path

EXE = ".exe" if os.name == "nt" else ""
HERE = Path(__file__).resolve().parent


def default_data_dir() -> Path:
    env = os.environ.get("CEA_DATA_DIR")
    if env:
        return Path(env)
    if os.name == "nt":
        return Path(os.environ.get("LOCALAPPDATA", str(Path.home() / "AppData" / "Local"))) / "CEA-Kinematics"
    return Path(os.environ.get("XDG_DATA_HOME", str(Path.home() / ".local" / "share"))) / "cea-kinematics"


def find_server(explicit: str | None) -> Path:
    for c in ([Path(explicit)] if explicit else []) + [HERE / f"cea-studio-server{EXE}"]:
        if c.is_file():
            return c
    sys.exit("cea_launch: cea-studio-server not found next to this script (use --server PATH)")


def find_ui(explicit: str | None) -> Path:
    for c in ([Path(explicit)] if explicit else []) + [HERE.parent / "share" / "cea-kinematics" / "ui", HERE.parent / "ui" / "dist"]:
        if (c / "index.html").is_file():
            return c
    sys.exit("cea_launch: the Studio UI bundle (index.html) was not found (use --ui-dir PATH; build it with npm run build in ui/)")


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args: object) -> None:  # no request log noise
        pass

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        super().end_headers()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-dir", help="recordings/ and geometry/ live here (default: %%LOCALAPPDATA%%\\CEA-Kinematics or ~/.local/share/cea-kinematics; env CEA_DATA_DIR)")
    ap.add_argument("--port", type=int, default=8765, help="server WebSocket port on 127.0.0.1 (default 8765; 0 = any free port)")
    ap.add_argument("--ui-port", type=int, default=5173, help="UI HTTP port on 127.0.0.1 (default 5173, the server's default allowed origin; 0 = any free port)")
    ap.add_argument("--token-ttl-seconds", type=int, default=3600)
    ap.add_argument("--ogen-exe", default=os.environ.get("CEA_OGEN_EXE"), help="optional OGEN 1.1.0 executable (Windows only)")
    ap.add_argument("--server", help="path to cea-studio-server (default: next to this script)")
    ap.add_argument("--ui-dir", help="path to the built UI (default: share/cea-kinematics/ui)")
    ap.add_argument("--check", action="store_true", help="start, verify the server and the UI answer, print one summary line (no tokens) and stop")
    a = ap.parse_args()

    def stop_requested(signum: int, frame: object) -> None:  # SIGTERM (POSIX) / Ctrl-Break (Windows): leave through the cleanup below
        raise KeyboardInterrupt

    for name in ("SIGTERM", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop_requested)

    server = find_server(a.server)
    ui = find_ui(a.ui_dir)
    data = Path(a.data_dir) if a.data_dir else default_data_dir()
    rec, geo = data / "recordings", data / "geometry"
    rec.mkdir(parents=True, exist_ok=True)
    geo.mkdir(parents=True, exist_ok=True)
    ui_port = a.ui_port or free_port()

    cmd = [str(server), "--port", str(a.port), "--recordings-dir", str(rec), "--geometry-dir", str(geo), "--token-ttl-seconds", str(a.token_ttl_seconds)]
    for origin in (f"http://127.0.0.1:{ui_port}", f"http://localhost:{ui_port}"):
        cmd += ["--origin", origin]  # the UI is served here; the server's own defaults cover port 5173
    if a.ogen_exe:
        cmd += ["--ogen-exe", a.ogen_exe]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, bufsize=1)
    try:
        line = proc.stdout.readline() if proc.stdout else ""
        try:
            info = json.loads(line)
            assert info["event"] == "listening"
        except Exception:
            sys.exit(f"cea_launch: the server did not report that it is listening (got {line!r}); exit code {proc.poll()}")

        handler = functools.partial(QuietHandler, directory=str(ui))
        httpd = http.server.ThreadingHTTPServer(("127.0.0.1", ui_port), handler)  # loopback only, by construction
        threading.Thread(target=httpd.serve_forever, daemon=True).start()

        ws = urllib.parse.quote(f"ws://127.0.0.1:{info['port']}/", safe="")
        base = f"http://127.0.0.1:{ui_port}/"
        if a.check:
            with urllib.request.urlopen(base, timeout=10) as r:
                ok = r.status == 200 and b"<div" in r.read()
            print(f"cea_launch --check: server ws://127.0.0.1:{info['port']}/ up, UI {base} {'ok' if ok else 'FAILED'}, data {data}")
            return 0 if ok else 1

        print(f"CEA Studio is running (loopback only, no TLS).  UI: {base}  Server: ws://127.0.0.1:{info['port']}/  Data: {data}")
        print("Open one of these (the token is in the URL fragment and is never sent over HTTP). They are credentials: keep this console private.")
        print(f"  operator: {base}#token={info['operator_token']}&url={ws}")
        print(f"  viewer:   {base}#token={info['viewer_token']}&url={ws}")
        print("Press Ctrl-C to stop.")
        proc.wait()
        return proc.returncode or 0
    except KeyboardInterrupt:
        return 0
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    sys.exit(main())

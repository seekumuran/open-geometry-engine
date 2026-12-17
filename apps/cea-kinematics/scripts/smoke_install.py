#!/usr/bin/env python3
"""Clean-install smoke test for a CEA-Kinematics-SWE release package. Extracts the zip into a brand-new temporary prefix and a brand-new data
directory (nothing from the source tree or build tree is on any path), then:

  1. verifies every file against MANIFEST.json and the zip against its .sha256
  2. runs `cea-studio-server --version` and `cea-geometry --version`
  3. imports a generated STL with `cea-geometry import` into the new data directory (offline geometry path, no OGEN)
  4. starts the Studio through cea_launch.py --check (server listening, tokens issued, UI answers over HTTP)
  5. confirms the server and the UI are NOT reachable on a non-loopback address of this machine
  6. runs uninstall.py and verifies only the package was removed (the data directory is left alone) and the prefix is gone

    python scripts/smoke_install.py --package dist/cea-kinematics-swe-<version>-<platform>.zip

Exit status 0 only if every step passed. Standard library only.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

EXE = ".exe" if os.name == "nt" else ""
FAILED: list[str] = []


def check(ok: bool, what: str) -> None:
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        FAILED.append(what)


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def box_stl(path: Path) -> None:
    p = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
    tri = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    b = bytearray(80) + struct.pack("<I", len(tri))
    for t in tri:
        b += struct.pack("<3f", 0, 0, 0)
        for v in t:
            b += struct.pack("<3f", *map(float, p[v]))
        b += b"\0\0"
    path.write_bytes(bytes(b))


def non_loopback_address() -> str | None:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))  # no packet is sent; this only selects the outbound interface address
            ip = s.getsockname()[0]
        return None if ip.startswith("127.") else ip
    except OSError:
        return None


def _server_running(prefix: Path) -> bool:
    """True if the package's cea-studio-server can still be removed only by killing it: tried by renaming the file onto itself (Windows locks a running exe)."""
    exe = prefix / "bin" / f"cea-studio-server{EXE}"
    probe = exe.with_name("probe.tmp")
    try:
        exe.rename(probe)
        probe.rename(exe)
        return False
    except OSError:
        return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--package", required=True)
    a = ap.parse_args()
    zpath = Path(a.package).resolve()

    sidecar = Path(str(zpath) + ".sha256")
    if sidecar.is_file():
        check(sidecar.read_text().split()[0] == sha256(zpath), "zip matches its .sha256")

    root = Path(tempfile.mkdtemp(prefix="cea-smoke-"))
    prefix, data = root / "prefix", root / "data"
    with zipfile.ZipFile(zpath) as z:
        z.extractall(root / "x")
        top = z.namelist()[0].split("/")[0]
    (root / "x" / top).rename(prefix)
    manifest = json.loads((prefix / "share" / "cea-kinematics" / "MANIFEST.json").read_text(encoding="utf-8"))
    bad = [f["path"] for f in manifest["files"] if not (prefix / f["path"]).is_file() or sha256(prefix / f["path"]) != f["sha256"]]
    check(not bad, f"all {len(manifest['files'])} files match MANIFEST.json {bad[:3] if bad else ''}")
    version = manifest["version"]
    print(f"      package {manifest['name']} {version} ({manifest['build_config']}, {manifest['platform']}), commit {manifest['git_commit'][:12]}")
    check(not manifest["binary_dll_dependencies"] or not any(d.lower() in ("libc++.dll", "libunwind.dll") for d in manifest["binary_dll_dependencies"]), "no toolchain runtime DLL is required")

    env = {k: v for k, v in os.environ.items() if k not in ("CEA_OGEN_EXE", "CEA_DATA_DIR", "CEA_STUDIO_SERVER")}
    env["PATH"] = os.pathsep.join(p for p in env.get("PATH", "").split(os.pathsep) if "llvm-mingw" not in p.lower() and "mingw" not in p.lower())  # the toolchain is not on the path

    server, geo = prefix / "bin" / f"cea-studio-server{EXE}", prefix / "bin" / f"cea-geometry{EXE}"
    r = subprocess.run([str(server), "--version"], capture_output=True, text=True, env=env)
    check(r.returncode == 0 and r.stdout.startswith(f"cea-studio-server {version} "), f"cea-studio-server --version -> {r.stdout.strip()!r}")
    r = subprocess.run([str(geo), "--version"], capture_output=True, text=True, env=env)
    check(r.returncode == 0 and r.stdout.startswith(f"cea-geometry {version} "), f"cea-geometry --version -> {r.stdout.strip()!r}")
    r = subprocess.run([str(server), "--help"], capture_output=True, text=True, env=env)
    check(r.returncode == 0 and "no TLS" in r.stdout, "cea-studio-server --help states the no-TLS boundary")

    stl = root / "box.stl"
    box_stl(stl)
    r = subprocess.run([str(geo), "import", str(stl), "--geometry-dir", str(data / "geometry"), "--tenant", "studio", "--name", "box", "--unit", "m", "--frame", "z-up"], capture_output=True, text=True, env=env)
    check(r.returncode == 0 and "imported studio/box" in r.stdout, f"cea-geometry import (no OGEN needed): {r.stdout.strip() or r.stderr.strip()}")

    launcher = [sys.executable, str(prefix / "bin" / "cea_launch.py"), "--data-dir", str(data), "--port", "0", "--ui-port", "0", "--check"]
    r = subprocess.run(launcher, capture_output=True, text=True, env=env, timeout=60)
    check(r.returncode == 0 and "up, UI" in r.stdout and "ok" in r.stdout, f"cea_launch.py --check: {r.stdout.strip() or r.stderr.strip()}")
    check("token" not in r.stdout.lower(), "the --check output carries no token")
    check((data / "recordings").is_dir() and (data / "geometry" / "studio" / "box.stl").is_file(), "data directory created with recordings/ and the imported geometry")

    ip = non_loopback_address()
    if ip is None:
        print("SKIP  non-loopback reachability (this machine has no non-loopback IPv4 address)")
    else:  # start the real thing again on fixed free ports and try this machine's LAN address
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            wsp = s.getsockname()[1]
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            uip = s.getsockname()[1]
        flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0  # so Ctrl-Break reaches only the launcher
        p = subprocess.Popen([sys.executable, str(prefix / "bin" / "cea_launch.py"), "--data-dir", str(data), "--port", str(wsp), "--ui-port", str(uip)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env, creationflags=flags)
        try:
            for _ in range(100):  # wait until loopback answers
                try:
                    socket.create_connection(("127.0.0.1", wsp), timeout=0.2).close()
                    socket.create_connection(("127.0.0.1", uip), timeout=0.2).close()
                    break
                except OSError:
                    import time
                    time.sleep(0.1)
            for port in (wsp, uip):
                try:
                    socket.create_connection((ip, port), timeout=2).close()
                    reachable = True
                except OSError:
                    reachable = False
                check(not reachable, f"port {port} is not reachable on {ip} (loopback only)")
        finally:
            import signal
            p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGTERM)  # the launcher stops its server on this signal
            try:
                p.wait(timeout=15)
            except subprocess.TimeoutExpired:
                p.kill()
            check(subprocess.run([str(server), "--version"], capture_output=True, env=env).returncode == 0 and not _server_running(prefix), "stopping the launcher also stopped its server")

    r = subprocess.run([sys.executable, str(prefix / "bin" / "uninstall.py"), "--prefix", str(prefix)], capture_output=True, text=True, env=env)
    check(r.returncode == 0, f"uninstall.py: {r.stdout.strip() or r.stderr.strip()}")
    left = [p for p in prefix.rglob("*") if p.is_file()] if prefix.exists() else []
    check(not left, f"the prefix holds no files after uninstall {[str(p) for p in left[:3]]}")
    check((data / "geometry" / "studio" / "box.stl").is_file(), "uninstall left the data directory (imported geometry) untouched")

    print(f"\nsmoke test {'FAILED: ' + '; '.join(FAILED) if FAILED else 'passed'}  (temporary directory {root})")
    return 1 if FAILED else 0


if __name__ == "__main__":
    sys.exit(main())

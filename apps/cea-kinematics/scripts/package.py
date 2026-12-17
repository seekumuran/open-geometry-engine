#!/usr/bin/env python3
"""Build the CEA-Kinematics-SWE release package from an existing CMake build tree.

    python software/scripts/package.py --build-dir build-release [--out DIR] [--ui-dir ui/dist]

Steps: `cmake --install <build> --component cea` into a staging directory, write share/cea-kinematics/MANIFEST.json (every file with its
SHA-256, plus version, build configuration, platform, toolchain and the git commit), and zip the staging directory in a fixed order with
fixed timestamps next to a .sha256 file. Standard library only; it packages what the build produced and does not compile anything.

Release builds are expected: the script refuses a sanitizer/Debug tree unless --allow-debug is given, and refuses a package that would need
the MinGW runtime DLLs it does not ship (use -DCEA_STATIC_RUNTIME=ON, the default for MinGW Release builds).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CEA = Path(__file__).resolve().parents[1]


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run(cmd: list[str], **kw) -> str:
    return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout.strip()


def cache_value(build: Path, key: str) -> str:
    m = re.search(rf"^{re.escape(key)}:[A-Z]+=(.*)$", (build / "CMakeCache.txt").read_text(encoding="utf-8", errors="replace"), re.M)
    return m.group(1).strip() if m else ""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build-dir", required=True)
    ap.add_argument("--out", help="output directory (default: <build-dir>/package, inside the git-ignored build tree)")
    ap.add_argument("--ui-dir", default=str(CEA / "ui" / "dist"))
    ap.add_argument("--allow-debug", action="store_true")
    a = ap.parse_args()

    build = Path(a.build_dir).resolve()
    out = Path(a.out).resolve() if a.out else build / "package"
    if not (build / "CMakeCache.txt").is_file():
        sys.exit(f"package: {build} is not a CMake build directory")
    btype = cache_value(build, "CMAKE_BUILD_TYPE")
    sanitized = [k for k in ("BLACKBOX_ENABLE_ASAN", "BLACKBOX_ENABLE_UBSAN", "BLACKBOX_ENABLE_TSAN") if cache_value(build, k) == "ON"]
    if (btype != "Release" or sanitized) and not a.allow_debug:
        sys.exit(f"package: refusing a {btype or 'unspecified'} build with sanitizers {sanitized or 'off'}; configure -DCMAKE_BUILD_TYPE=Release with ASAN/UBSAN off (or --allow-debug)")
    if not (Path(a.ui_dir) / "index.html").is_file():
        sys.exit(f"package: the UI bundle {a.ui_dir}/index.html does not exist (cd software/ui && npm ci && npm run build, then re-run cmake to pick it up)")

    stage = out / "stage"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    run(["cmake", "--install", str(build), "--component", "cea", "--prefix", str(stage)])
    if not (stage / "share" / "cea-kinematics" / "ui" / "index.html").is_file():
        sys.exit("package: the UI was not installed (it was not built when CMake last configured: re-run cmake on the build tree after npm run build)")

    exe = ".exe" if sys.platform == "win32" else ""
    version_line = run([str(stage / "bin" / f"cea-studio-server{exe}"), "--version"])
    m = re.match(r"cea-studio-server (\S+) \((\w+)\)", version_line)
    if not m:
        sys.exit(f"package: unexpected --version output: {version_line!r}")
    version, config = m.group(1), m.group(2)

    # A package that needs a toolchain runtime it does not ship cannot start on a clean machine.
    deps: list[str] = []
    objdump = shutil.which("objdump")
    if objdump and sys.platform == "win32":
        for b in ("cea-studio-server", "cea-geometry"):
            for line in run([objdump, "-p", str(stage / "bin" / f"{b}{exe}")]).splitlines():
                if "DLL Name:" in line:
                    deps.append(line.split(":", 1)[1].strip())
        bad = sorted({d for d in deps if d.lower() in ("libc++.dll", "libunwind.dll", "libstdc++-6.dll", "libgcc_s_seh-1.dll", "libwinpthread-1.dll")})
        if bad:
            sys.exit(f"package: the binaries need {bad}, which the package does not ship; build with -DCEA_STATIC_RUNTIME=ON")

    commit = run(["git", "rev-parse", "HEAD"], cwd=REPO)
    dirty = bool(run(["git", "status", "--porcelain", "--", "software"], cwd=REPO))
    built = int(run(["git", "log", "-1", "--format=%ct"], cwd=REPO))  # commit time: the same commit gives the same manifest
    cxx = cache_value(build, "CMAKE_CXX_COMPILER")
    compiler = run([cxx, "--version"]).splitlines()[0] if cxx else ""

    files = [{"path": p.relative_to(stage).as_posix(), "size": p.stat().st_size, "sha256": sha256(p)} for p in sorted(stage.rglob("*")) if p.is_file()]
    manifest = {
        "name": "cea-kinematics-swe",
        "version": version,
        "build_config": config,
        "platform": f"{sys.platform}-{platform.machine().lower()}",
        "compiler": compiler,
        "static_runtime": cache_value(build, "CEA_STATIC_RUNTIME") == "ON",
        "git_commit": commit,
        "git_dirty": dirty,
        "commit_time_unix": built,
        "binary_dll_dependencies": sorted(set(deps)),
        "supported": "software-simulated devices on the local machine; loopback only; no TLS (see docs/DEPLOYMENT.md)",
        "files": files,
    }
    mpath = stage / "share" / "cea-kinematics" / "MANIFEST.json"
    with open(mpath, "w", encoding="utf-8", newline="\n") as fh:  # LF on every platform: the manifest and the sidecar must hash and verify identically everywhere
        fh.write(json.dumps(manifest, indent=2, sort_keys=True) + "\n")

    tag = f"{manifest['platform']}"
    zpath = out / f"cea-kinematics-swe-{version}-{tag}.zip"
    if zpath.exists():
        zpath.unlink()
    stamp = (max(built, 315532800),)  # zip cannot store before 1980
    import time
    t = time.gmtime(stamp[0])[:6]
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for p in sorted(stage.rglob("*")):
            if p.is_file():
                info = zipfile.ZipInfo(f"cea-kinematics-swe-{version}/" + p.relative_to(stage).as_posix(), date_time=t)
                info.compress_type = zipfile.ZIP_DEFLATED
                info.external_attr = (0o755 if p.suffix in ("", ".exe", ".py") else 0o644) << 16
                z.writestr(info, p.read_bytes())
    digest = sha256(zpath)
    with open(out / (zpath.name + ".sha256"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(f"{digest}  {zpath.name}\n")
    print(f"package: {zpath}  ({zpath.stat().st_size / 1e6:.1f} MB, {len(files)} files + manifest)")
    print(f"package: sha256 {digest}")
    print(f"package: version {version} ({config}), commit {commit[:12]}{' + uncommitted changes' if dirty else ''}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

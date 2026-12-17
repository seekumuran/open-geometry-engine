#!/usr/bin/env python3
"""Remove an installed CEA-Kinematics-SWE package: exactly the files listed in share/cea-kinematics/MANIFEST.json, then the directories that
become empty. It never touches the data directory (recordings, imported geometry), never follows a path outside the prefix and never
deletes a file that was modified after installation unless --force is given.

    python uninstall.py [--prefix DIR] [--dry-run] [--force]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--prefix", default=str(Path(__file__).resolve().parent.parent), help="installation prefix (default: the parent of this script's directory)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--force", action="store_true", help="also remove files whose content no longer matches the manifest")
    a = ap.parse_args()

    prefix = Path(a.prefix).resolve()
    manifest = prefix / "share" / "cea-kinematics" / "MANIFEST.json"
    if not manifest.is_file():
        print(f"uninstall: {manifest} not found: this is not a CEA package prefix (nothing removed)", file=sys.stderr)
        return 2
    files = json.loads(manifest.read_text(encoding="utf-8"))["files"]
    removed = kept = 0
    dirs: set[Path] = set()
    for entry in files:
        p = (prefix / entry["path"]).resolve()
        if prefix not in p.parents:  # a manifest can never aim this script outside the prefix
            print(f"uninstall: refusing {entry['path']} (outside the prefix)", file=sys.stderr)
            return 2
        if not p.is_file():
            continue
        if not a.force and sha256(p) != entry["sha256"]:
            print(f"uninstall: keeping {entry['path']} (modified since installation; --force removes it)")
            kept += 1
            continue
        dirs.update(q for q in p.parents if q != prefix and prefix in q.parents)
        if not a.dry_run:
            try:
                p.unlink()
            except PermissionError:
                print(f"uninstall: keeping {entry['path']} (in use: stop the Studio server first)")
                kept += 1
                continue
        removed += 1
    if not a.dry_run:
        for d in sorted(dirs, key=lambda q: len(q.parts), reverse=True):  # deepest first; only directories that are now empty
            try:
                d.rmdir()
            except OSError:
                pass
        try:
            manifest.unlink()
        except OSError:
            pass
        for d in (manifest.parent, manifest.parent.parent):
            try:
                d.rmdir()
            except OSError:
                pass
    print(f"uninstall: {'would remove' if a.dry_run else 'removed'} {removed} file(s), kept {kept}; recordings and geometry (the data directory) were not touched")
    return 0 if kept == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

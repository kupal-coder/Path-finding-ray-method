#!/usr/bin/env python3
"""Zip extractor that rejects path-traversal (zip-slip) entries."""
import sys
import zipfile
from pathlib import Path


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: safe_extract.py <archive.zip> <dest_dir>", file=sys.stderr)
        return 2
    src, dest = sys.argv[1], sys.argv[2]
    dest_path = Path(dest).resolve()
    with zipfile.ZipFile(src) as zf:
        for member in zf.infolist():
            name = member.filename
            if name.startswith("/") or name.startswith("\\"):
                raise SystemExit(f"refusing absolute path in archive: {name!r}")
            parts = Path(name.replace("\\", "/")).parts
            if ".." in parts:
                raise SystemExit(f"refusing traversal path in archive: {name!r}")
            target = (dest_path / Path(name.replace("\\", "/"))).resolve()
            if not str(target).startswith(str(dest_path)):
                raise SystemExit(f"refusing path outside destination: {name!r}")
        zf.extractall(dest_path)
    print(f"extracted {len(zf.infolist())} entries to {dest_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

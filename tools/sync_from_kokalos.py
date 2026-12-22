#!/usr/bin/env python3
"""Copy kokalos's generated <ros2_control> block for humanoid_streamlined into icarus.

kokalos (rj2910/kokalos) owns the bus table: which motor sits on which CAN line or servo bus,
with which id and start-up gains. icarus uses that block verbatim for hardware:=real and copies
its joint names and interfaces for hardware:=mock, so mock and real are the same to controllers.

Usage:  uv run tools/sync_from_kokalos.py /path/to/kokalos [REV]   then  uv run tools/generate.py
"""
from __future__ import annotations

import json
import subprocess
import sys

from icarus_lib import KOKALOS_BLOCK, PROVENANCE, ROBOT

SRC = f"urdf/{ROBOT}.ros2_control.xml"


def git(repo: str, *args: str) -> str:
    return subprocess.run(["git", "-C", repo, *args], check=True, capture_output=True,
                          text=True).stdout


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    repo, rev = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "HEAD")
    commit = git(repo, "rev-parse", f"{rev}^{{commit}}").strip()
    KOKALOS_BLOCK.parent.mkdir(parents=True, exist_ok=True)
    KOKALOS_BLOCK.write_text(git(repo, "show", f"{commit}:{SRC}"))
    prov = json.loads(PROVENANCE.read_text())
    prov["kokalos"] = {"source_repo": "https://github.com/rj2910/kokalos", "source_commit": commit,
                       "path": SRC, "copied_to": str(KOKALOS_BLOCK.relative_to(PROVENANCE.parent))}
    PROVENANCE.write_text(json.dumps(prov, indent=2) + "\n")
    print(f"Copied {SRC} from kokalos {commit[:10]}.")


if __name__ == "__main__":
    main()

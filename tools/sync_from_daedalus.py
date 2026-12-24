#!/usr/bin/env python3
"""Copy the generated humanoid_streamlined models from a Daedalus commit into icarus.

The URDF, MJCF, scene, checks and meshes are built from the CAD in Daedalus
(`uv run sim/build_fast.py humanoid_streamlined 8`). icarus never edits them by hand: re-run this
after each rebuild, then `uv run tools/generate.py` and `uv run tools/check_models.py`.

checks.json is not copied as Daedalus has it: build_fast.py doesn't rewrite it, so Daedalus's copy can
describe an older model (v0.3.0 shipped one that said 41.18 kg for a 41.29 kg model). Instead this
script runs Daedalus's own `sim/checks.py` on the commit's model, in a scratch copy of the commit,
and imports what it writes. Needs uv on PATH.

Only two lines change on the way in, so ROS and MuJoCo find the meshes in the new layout:
  * URDF  mesh filename="meshes/X"  ->  "package://icarus_description/meshes/X"
  * MJCF  <compiler meshdir="meshes">  ->  meshdir="../meshes"

Usage:  uv run tools/sync_from_daedalus.py /path/to/Daedalus [REV]   (REV defaults to HEAD)
"""
from __future__ import annotations

import io
import json
import shutil
import subprocess
import sys
import tarfile
import tempfile
from datetime import date
from pathlib import Path

from icarus_lib import (BUILD_REPORT, CHECKS, MESHES, MJCF, PROVENANCE, ROBOT, SCENE, SPEC, URDF)

SRC = {
    URDF: f"sim/{ROBOT}/{ROBOT}.urdf",
    MJCF: f"sim/{ROBOT}/{ROBOT}.xml",
    SCENE: f"sim/{ROBOT}/scene.xml",
    CHECKS: f"sim/{ROBOT}/checks.json",
    BUILD_REPORT: f"sim/{ROBOT}/build_report.json",
    SPEC: f"spec/examples/{ROBOT}.robot.json",
}
MESH_SRC = f"sim/{ROBOT}/meshes"

URDF_MESH_FROM = 'filename="meshes/'
URDF_MESH_TO = 'filename="package://icarus_description/meshes/'
MJCF_MESHDIR_FROM = 'meshdir="meshes"'
MJCF_MESHDIR_TO = 'meshdir="../meshes"'


def git(repo: str, *args: str) -> bytes:
    return subprocess.run(["git", "-C", repo, *args], check=True, capture_output=True).stdout


def rewrite(dest, text: str) -> str:
    if dest == URDF:
        if URDF_MESH_FROM not in text:
            raise SystemExit("URDF: no relative mesh paths found; did the generator change?")
        return text.replace(URDF_MESH_FROM, URDF_MESH_TO)
    if dest == MJCF:
        if text.count(MJCF_MESHDIR_FROM) != 1:
            raise SystemExit("MJCF: expected exactly one meshdir=\"meshes\"")
        return text.replace(MJCF_MESHDIR_FROM, MJCF_MESHDIR_TO)
    return text


def fresh_checks(repo: str, commit: str) -> str:
    """Run Daedalus's sim/checks.py on this commit's model in a scratch copy; return checks.json."""
    with tempfile.TemporaryDirectory() as tmp:
        tar = tarfile.open(fileobj=io.BytesIO(git(repo, "archive", commit, "sim", "spec")))
        tar.extractall(tmp, filter="data")
        out = Path(tmp) / SRC[CHECKS]
        out.unlink()
        run = subprocess.run(["uv", "run", "--quiet", "sim/checks.py", ROBOT], cwd=tmp,
                             capture_output=True, text=True)
        print(run.stdout.rstrip())
        if run.returncode != 0 or not out.exists():
            raise SystemExit(f"Daedalus sim/checks.py failed on {commit[:10]}:\n{run.stderr}")
        return out.read_text()


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    repo = sys.argv[1]
    rev = sys.argv[2] if len(sys.argv) > 2 else "HEAD"
    commit = git(repo, "rev-parse", f"{rev}^{{commit}}").decode().strip()

    stale = json.loads(git(repo, "show", f"{commit}:{SRC[CHECKS]}"))
    checks_text = fresh_checks(repo, commit)
    for dest, src in SRC.items():
        text = checks_text if dest == CHECKS else git(repo, "show", f"{commit}:{src}").decode()
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(rewrite(dest, text))

    if MESHES.exists():
        shutil.rmtree(MESHES)
    MESHES.mkdir(parents=True)
    tar = tarfile.open(fileobj=io.BytesIO(git(repo, "archive", commit, MESH_SRC)))
    n = 0
    for member in tar.getmembers():
        if member.isfile():
            name = member.name.rsplit("/", 1)[-1]
            (MESHES / name).write_bytes(tar.extractfile(member).read())
            n += 1

    paths = list(SRC.values()) + [MESH_SRC]
    last = git(repo, "log", "-1", "--format=%H%x09%ad%x09%s", "--date=short", commit, "--",
               *paths).decode().strip().split("\t")
    spec = json.loads(SPEC.read_text())
    report = json.loads(BUILD_REPORT.read_text())
    prov = {
        "source_repo": "https://github.com/rj2910/Daedalus",
        "source_commit": commit,
        "source_commit_date": git(repo, "log", "-1", "--format=%ad", "--date=iso-strict",
                                  commit).decode().strip(),
        "last_commit_touching_models": {"sha": last[0], "date": last[1], "subject": last[2]},
        "imported_on": date.today().isoformat(),
        "paths": {str(d.relative_to(URDF.parents[2])): s for d, s in SRC.items()}
        | {"icarus_description/meshes/": MESH_SRC + "/"},
        "mesh_files": n,
        "rewrites": [f"URDF {URDF_MESH_FROM} -> {URDF_MESH_TO}",
                     f"MJCF {MJCF_MESHDIR_FROM} -> {MJCF_MESHDIR_TO}"],
        "checks_json": {
            "regenerated_with": f"Daedalus sim/checks.py {ROBOT} at {commit[:10]}",
            "daedalus_copy_model_total_kg": stale.get("mass", {}).get("model_total_kg"),
            "regenerated_model_total_kg": json.loads(checks_text)["mass"]["model_total_kg"],
        },
        "spec_total_mass_kg": spec["estimates"]["total_mass_kg"],
        "model_mass_kg": report["mass"]["total_kg"],
        "model_built_against_spec_mass_kg": report["mass"].get("spec_estimate_total_kg"),
        "regenerate_in_daedalus": f"uv run sim/build_fast.py {ROBOT} 8",
    }
    # keep sections other tools own (e.g. "kokalos" from sync_from_kokalos.py)
    if PROVENANCE.exists():
        prov = {**{k: v for k, v in json.loads(PROVENANCE.read_text()).items() if k not in prov}, **prov}
    PROVENANCE.write_text(json.dumps(prov, indent=2) + "\n")
    print(f"Imported {len(SRC)} files and {n} meshes from Daedalus {commit[:10]}.")


if __name__ == "__main__":
    main()

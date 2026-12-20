#!/usr/bin/env python3
"""Workspace validation, clean package staging, var initialization, and build metadata."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

FORBIDDEN_PACKAGES = {"r550_sim"}
# Ref: docs/REFERENCE.md#ENV-CONFIG (5 persistent runtime subdirectories under var)
VAR_SUBDIRS = ("certs", "config", "maps", "bags", "logs")


def _norm_path(raw: str) -> Path:
    return Path(os.path.abspath(os.path.realpath(os.path.expanduser(raw))))


def _is_same_or_subpath(child: Path, parent: Path) -> bool:
    try:
        child.relative_to(parent)
        return True
    except ValueError:
        return False


def _paths_overlap(a: Path, b: Path) -> bool:
    return _is_same_or_subpath(a, b) or _is_same_or_subpath(b, a)


def validate_paths(repo_raw: str, ws_raw: str, var_raw: str) -> tuple[Path, Path, Path]:
    """Validate repo, ws, and var against overlap and forbidden root/tilde locations."""
    for label, raw in (("ws", ws_raw), ("var", var_raw)):
        if raw.strip().startswith("~"):
            raise ValueError(
                f"Forbidden {label} path ({raw}): must not use unexpanded home tilde (~)"
            )

    repo = _norm_path(repo_raw)
    ws = _norm_path(ws_raw)
    var = _norm_path(var_raw)

    if not (repo / "tools" / "runtime_packages.txt").is_file():
        raise ValueError(f"Invalid source repository (missing tools/runtime_packages.txt): {repo}")

    if _paths_overlap(ws, repo):
        raise ValueError(f"Workspace ({ws}) must not overlap or contain source repository ({repo})")
    if _paths_overlap(var, repo):
        raise ValueError(f"Var directory ({var}) must not overlap or contain source repository ({repo})")
    if _paths_overlap(ws, var):
        raise ValueError(f"Workspace ({ws}) must not overlap or contain var directory ({var})")

    # Why: host user-space paths (/home/*, $HOME) are allowed for non-root Docker mounts,
    # while /root stays forbidden so runtime state never lives under root's home.
    forbidden_roots: list[Path] = [Path("/root")]

    for label, target in (("ws", ws), ("var", var)):
        for root in forbidden_roots:
            if _is_same_or_subpath(target, root):
                raise ValueError(
                    f"Forbidden {label} path ({target}): must not reside under root ({root})"
                )

    return repo, ws, var


def read_runtime_packages(manifest_path: Path) -> list[str]:
    """Read and validate tools/runtime_packages.txt."""
    packages: list[str] = []
    for raw_line in manifest_path.read_text(encoding="utf-8").splitlines():
        pkg = raw_line.strip()
        if not pkg or pkg.startswith("#"):
            continue
        if pkg in FORBIDDEN_PACKAGES:
            raise ValueError(f"Forbidden simulation package in runtime list: {pkg}")
        if pkg not in packages:
            packages.append(pkg)
    if not packages:
        raise ValueError(f"No packages listed in {manifest_path}")
    return packages


def _strip_python_caches(root: Path) -> None:
    for cache_dir in list(root.rglob("__pycache__")):
        if cache_dir.is_dir():
            shutil.rmtree(cache_dir)
    for pyc in list(root.rglob("*.pyc")):
        if pyc.is_file():
            pyc.unlink()


def _clean_pkg_dirs(ws: Path, pkg: str) -> None:
    for sub in ("src", "build", "install"):
        target = ws / sub / pkg
        if target.exists() or target.is_symlink():
            if target.is_symlink() or target.is_file():
                target.unlink()
            else:
                shutil.rmtree(target)


def stage_workspace(repo: Path, ws: Path, var: Path, allow_missing: bool) -> list[str]:
    """Stage runtime packages cleanly into ws/src and initialize var subdirectories."""
    packages = read_runtime_packages(repo / "tools" / "runtime_packages.txt")
    src_root = repo / "src"

    staged: list[str] = []
    for pkg in packages:
        pkg_src = src_root / pkg
        if not pkg_src.is_dir():
            if allow_missing:
                continue
            raise ValueError(f"Missing runtime package directory: {pkg_src}")
        staged.append(pkg)

    ws_src = ws / "src"
    ws_src.mkdir(parents=True, exist_ok=True)

    # Remove any previously staged packages no longer in the active staged list.
    for existing in list(ws_src.iterdir()):
        if existing.name not in staged:
            _clean_pkg_dirs(ws, existing.name)

    for pkg in staged:
        _clean_pkg_dirs(ws, pkg)
        dst = ws_src / pkg
        shutil.copytree(src_root / pkg, dst, symlinks=True)
        _strip_python_caches(dst)

    for sub in VAR_SUBDIRS:
        (var / sub).mkdir(parents=True, exist_ok=True)

    return staged


def _git_output(repo: Path, *args: str) -> str | None:
    res = subprocess.run(
        ["git", "-C", str(repo), *args],
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        return None
    return res.stdout.strip()


def write_build_info(repo: Path, ws: Path, packages: list[str], stage_only: bool) -> Path:
    """Write ws/BUILD_INFO.json with repository provenance and staged package list."""
    commit = _git_output(repo, "rev-parse", "HEAD") or "unknown"
    branch = _git_output(repo, "rev-parse", "--abbrev-ref", "HEAD") or "unknown"
    porcelain = _git_output(repo, "status", "--porcelain")
    dirty = bool(porcelain) if porcelain is not None else False
    built_at = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    payload = {
        "branch": branch,
        "commit": commit,
        "dirty": dirty,
        "built_at": built_at,
        "packages": packages,
        "repo": str(repo),
        "stage_only": stage_only,
    }
    out_path = ws / "BUILD_INFO.json"
    out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return out_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    for name in ("validate", "stage", "write-build-info"):
        p = sub.add_parser(name)
        p.add_argument("--repo", required=True)
        p.add_argument("--ws", required=True)
        p.add_argument("--var", required=True)
        if name == "stage":
            p.add_argument("--allow-missing", action="store_true")
        if name == "write-build-info":
            p.add_argument("--packages", nargs="*", default=[])
            p.add_argument("--stage-only", action="store_true")

    args = parser.parse_args(argv)
    try:
        repo, ws, var = validate_paths(args.repo, args.ws, args.var)
        if args.cmd == "validate":
            return 0
        if args.cmd == "stage":
            staged = stage_workspace(repo, ws, var, allow_missing=args.allow_missing)
            print(" ".join(staged))
            return 0
        if args.cmd == "write-build-info":
            write_build_info(repo, ws, list(args.packages), stage_only=args.stage_only)
            return 0
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

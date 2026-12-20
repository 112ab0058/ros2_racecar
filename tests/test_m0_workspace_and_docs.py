"""Black-box CLI & filesystem seam tests for Milestone M0 (T-M0-env)."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
SYNC_SCRIPT = REPO_ROOT / "tools" / "sync_and_build.sh"
RUNTIME_PKGS_FILE = REPO_ROOT / "tools" / "runtime_packages.txt"
PREFLIGHT_SCRIPT = REPO_ROOT / "tools" / "preflight.py"
CHECK_MD_LINKS_SCRIPT = REPO_ROOT / "tools" / "check_md_links.py"

EXPECTED_RUNTIME_PKGS = [
    "r550_msgs",
    "r550_description",
    "r550_base",
    "r550_lidar",
    "r550_navigation",
    "r550_mission",
    "r550_web",
    "r550_vlm",
    "r550_hsv",
    "r550_fusion",
    "r550_bringup",
]


def _git(repo: Path, *args: str) -> str:
    res = subprocess.run(
        ["git", "-C", str(repo), *args],
        check=True,
        capture_output=True,
        text=True,
    )
    return res.stdout.strip()


def _init_mock_repo(base: Path, packages: list[str] | None = None, include_sim: bool = True) -> Path:
    """Create a minimal git repo with runtime_packages.txt, sync scripts, and dummy packages."""
    repo = base / "wro_r550-ros2-racecar"
    (repo / "tools").mkdir(parents=True)
    shutil.copy2(RUNTIME_PKGS_FILE, repo / "tools" / "runtime_packages.txt")
    if SYNC_SCRIPT.exists():
        shutil.copy2(SYNC_SCRIPT, repo / "tools" / "sync_and_build.sh")
    ops = REPO_ROOT / "tools" / "workspace_ops.py"
    if ops.exists():
        shutil.copy2(ops, repo / "tools" / "workspace_ops.py")

    pkg_list = packages if packages is not None else list(EXPECTED_RUNTIME_PKGS)
    for pkg in pkg_list:
        pkg_dir = repo / "src" / pkg
        (pkg_dir / pkg).mkdir(parents=True)
        (pkg_dir / pkg / "__init__.py").write_text(f"# {pkg}\n", encoding="utf-8")
        (pkg_dir / pkg / "__pycache__").mkdir()
        (pkg_dir / pkg / "__pycache__" / "stale.cpython-312.pyc").write_bytes(b"\x00\x01")
        (pkg_dir / "package.xml").write_text(f"<package><name>{pkg}</name></package>\n", encoding="utf-8")

    if include_sim:
        sim_dir = repo / "src" / "r550_sim"
        (sim_dir / "r550_sim").mkdir(parents=True)
        (sim_dir / "package.xml").write_text("<package><name>r550_sim</name></package>\n", encoding="utf-8")

    _git(repo, "init", "-b", "main")
    _git(repo, "config", "user.email", "test@example.com")
    _git(repo, "config", "user.name", "R550 Test")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "init mock repo")
    return repo


def _run_sync(repo: Path, ws: Path, var: Path, *extra_args: str, env_extra: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    env = os.environ.copy()
    env["R550_REPO_DIR"] = str(repo)
    env["R550_WS_DIR"] = str(ws)
    env["R550_VAR_DIR"] = str(var)
    if env_extra:
        env.update(env_extra)
    return subprocess.run(
        ["bash", str(repo / "tools" / "sync_and_build.sh"), *extra_args],
        env=env,
        capture_output=True,
        text=True,
    )


def test_runtime_packages_list_excludes_sim() -> None:
    lines = [
        line.strip()
        for line in RUNTIME_PKGS_FILE.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    assert lines == EXPECTED_RUNTIME_PKGS
    assert "r550_sim" not in lines


def test_stage_only_extracts_runtime_excludes_sim_inits_var_and_build_info() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base, include_sim=True)
        ws = base / "ws"
        var = base / "var"

        res = _run_sync(repo, ws, var, "--stage-only")
        assert res.returncode == 0, res.stderr

        # Runtime packages staged, r550_sim excluded, bytecode stripped
        for pkg in EXPECTED_RUNTIME_PKGS:
            assert (ws / "src" / pkg / "package.xml").is_file()
            assert not list((ws / "src" / pkg).rglob("*.pyc"))
            assert not list((ws / "src" / pkg).rglob("__pycache__"))
        assert not (ws / "src" / "r550_sim").exists()

        # var 5-subdirectory initialization
        for sub in ("certs", "config", "maps", "bags", "logs"):
            assert (var / sub).is_dir()

        # BUILD_INFO.json metadata
        build_info = json.loads((ws / "BUILD_INFO.json").read_text(encoding="utf-8"))
        assert build_info["branch"] == "main"
        assert build_info["commit"] == _git(repo, "rev-parse", "HEAD")
        assert build_info["dirty"] is False
        assert build_info["packages"] == EXPECTED_RUNTIME_PKGS
        assert isinstance(build_info["built_at"], str) and build_info["built_at"].endswith("Z")


def test_stale_files_and_removed_packages_are_cleaned() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base)
        ws = base / "ws"
        var = base / "var"

        # Add an extra file inside r550_base and stage
        extra_file = repo / "src" / "r550_base" / "r550_base" / "old_node.py"
        extra_file.write_text("# stale soon\n", encoding="utf-8")
        _git(repo, "add", ".")
        _git(repo, "commit", "-m", "add old_node")

        assert _run_sync(repo, ws, var, "--stage-only").returncode == 0
        assert (ws / "src" / "r550_base" / "r550_base" / "old_node.py").is_file()

        # Simulate prior build/install artifacts and a removed package
        (ws / "build" / "r550_base").mkdir(parents=True)
        (ws / "build" / "r550_base" / "stale.o").write_text("obj", encoding="utf-8")
        (ws / "install" / "r550_base").mkdir(parents=True)
        (ws / "install" / "r550_base" / "stale.py").write_text("py", encoding="utf-8")

        (ws / "src" / "removed_pkg").mkdir(parents=True)
        (ws / "src" / "removed_pkg" / "leftover.txt").write_text("stale", encoding="utf-8")
        (ws / "build" / "removed_pkg").mkdir(parents=True)
        (ws / "install" / "removed_pkg").mkdir(parents=True)

        # Delete source file and re-stage
        extra_file.unlink()
        res = _run_sync(repo, ws, var, "--stage-only")
        assert res.returncode == 0, res.stderr

        assert not (ws / "src" / "r550_base" / "r550_base" / "old_node.py").exists()
        assert not (ws / "build" / "r550_base").exists()
        assert not (ws / "install" / "r550_base").exists()
        assert not (ws / "src" / "removed_pkg").exists()
        assert not (ws / "build" / "removed_pkg").exists()
        assert not (ws / "install" / "removed_pkg").exists()

        info = json.loads((ws / "BUILD_INFO.json").read_text(encoding="utf-8"))
        assert info["dirty"] is True


def test_allow_missing_stages_available_and_removes_missing_staged_pkg() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base, packages=["r550_msgs", "r550_base"])
        ws = base / "ws"
        var = base / "var"

        # Without --allow-missing, missing packages fail
        fail_res = _run_sync(repo, ws, var, "--stage-only")
        assert fail_res.returncode != 0

        # With --allow-missing, existing ones stage cleanly
        ok_res = _run_sync(repo, ws, var, "--stage-only", "--allow-missing")
        assert ok_res.returncode == 0, ok_res.stderr
        assert (ws / "src" / "r550_msgs").is_dir()
        assert (ws / "src" / "r550_base").is_dir()
        assert not (ws / "src" / "r550_vlm").exists()

        info = json.loads((ws / "BUILD_INFO.json").read_text(encoding="utf-8"))
        assert info["packages"] == ["r550_msgs", "r550_base"]


@pytest.mark.parametrize(
    "bad_ws_rel",
    [
        "wro_r550-ros2-racecar",
        "wro_r550-ros2-racecar/ws",
        ".",  # parent containing repo
    ],
)
def test_rejects_ws_overlapping_repo(bad_ws_rel: str) -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base)
        bad_ws = (base / bad_ws_rel).resolve()
        var = base / "var"
        res = _run_sync(repo, bad_ws, var, "--stage-only")
        assert res.returncode != 0
        assert "overlap" in res.stderr.lower()


def test_rejects_ws_or_var_under_home_or_root() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base)
        fake_home = base / "fake_home"
        fake_home.mkdir()

        res_ws_home = _run_sync(
            repo,
            fake_home / "ws",
            base / "var",
            "--stage-only",
            env_extra={"HOME": str(fake_home)},
        )
        assert res_ws_home.returncode == 0, res_ws_home.stderr

        res_var_home = _run_sync(
            repo,
            base / "ws",
            fake_home / "var",
            "--stage-only",
            env_extra={"HOME": str(fake_home)},
        )
        assert res_var_home.returncode == 0, res_var_home.stderr

        res_root = _run_sync(repo, Path("/root/r550_ws_bad"), base / "var", "--stage-only")
        assert res_root.returncode != 0
        assert "forbidden" in res_root.stderr.lower()

        res_home_literal = subprocess.run(
            [
                "python3",
                str(repo / "tools" / "workspace_ops.py"),
                "validate",
                "--repo",
                str(repo),
                "--ws",
                "/home/someone/ws",
                "--var",
                str(base / "var"),
            ],
            capture_output=True,
            text=True,
        )
        assert res_home_literal.returncode == 0, res_home_literal.stderr


def test_rejects_r550_sim_in_runtime_packages_list() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = _init_mock_repo(base)
        (repo / "tools" / "runtime_packages.txt").write_text("r550_msgs\nr550_sim\n", encoding="utf-8")
        res = _run_sync(repo, base / "ws", base / "var", "--stage-only")
        assert res.returncode != 0
        assert "r550_sim" in res.stderr


def test_pull_fast_forwards_and_reexecs_latest_script() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        bare = base / "remote.git"
        subprocess.run(["git", "init", "--bare", "-b", "main", str(bare)], check=True, capture_output=True)

        # Clone into repo and push initial state
        repo = _init_mock_repo(base)
        _git(repo, "remote", "add", "origin", str(bare))
        _git(repo, "push", "-u", "origin", "main")

        # Another clone pushes an update to r550_msgs + a marker in sync_and_build.sh
        other = base / "other_clone"
        subprocess.run(["git", "clone", str(bare), str(other)], check=True, capture_output=True)
        _git(other, "config", "user.email", "test@example.com")
        _git(other, "config", "user.name", "R550 Test")
        (other / "src" / "r550_msgs" / "pulled_marker.txt").write_text("from_remote\n", encoding="utf-8")
        _git(other, "add", ".")
        _git(other, "commit", "-m", "remote update")
        _git(other, "push", "origin", "main")
        expected_sha = _git(other, "rev-parse", "HEAD")

        ws = base / "ws"
        var = base / "var"
        res = _run_sync(repo, ws, var, "--pull", "--stage-only")
        assert res.returncode == 0, res.stderr
        assert (ws / "src" / "r550_msgs" / "pulled_marker.txt").read_text(encoding="utf-8") == "from_remote\n"
        info = json.loads((ws / "BUILD_INFO.json").read_text(encoding="utf-8"))
        assert info["commit"] == expected_sha


def _make_fake_sys_tools(bin_dir: Path, linger_out: str, iw_out: str, iface: str = "wlan0") -> tuple[Path, Path]:
    bin_dir.mkdir(parents=True, exist_ok=True)
    loginctl = bin_dir / "loginctl"
    loginctl.write_text(f"#!/usr/bin/env bash\necho '{linger_out}'\n", encoding="utf-8")
    loginctl.chmod(0o755)

    iw = bin_dir / "iw"
    iw.write_text(f"#!/usr/bin/env bash\necho '{iw_out}'\n", encoding="utf-8")
    iw.chmod(0o755)

    sys_net = bin_dir.parent / "sys_net"
    (sys_net / iface / "wireless").mkdir(parents=True)
    return bin_dir, sys_net


def test_preflight_passes_when_linger_yes_wifi_off_and_devices_free() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        bin_dir, sys_net = _make_fake_sys_tools(base / "bin", "Linger=yes", "Power save: off")
        dev_a = base / "dev_c30d"
        dev_b = base / "dev_n10p"
        dev_a.write_text("", encoding="utf-8")
        dev_b.write_text("", encoding="utf-8")

        env = os.environ.copy()
        env["PATH"] = f"{bin_dir}:{env['PATH']}"
        res = subprocess.run(
            [
                "python3",
                str(PREFLIGHT_SCRIPT),
                "--json",
                "--user",
                "user2",
                "--sys-class-net",
                str(sys_net),
                "--device",
                str(dev_a),
                "--device",
                str(dev_b),
                "--require-devices",
            ],
            env=env,
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, res.stderr
        data = json.loads(res.stdout)
        assert data["ok"] is True
        assert data["linger"]["ok"] is True
        assert data["wifi_power_save"]["ok"] is True
        assert data["devices"]["ok"] is True
        assert all(not d["occupied_by"] for d in data["devices"]["items"])


def test_preflight_detects_real_open_fd_collision() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        bin_dir, sys_net = _make_fake_sys_tools(base / "bin", "Linger=yes", "Power save: off")
        dev_c30d = base / "fake_ttyACM0"
        dev_c30d.write_text("", encoding="utf-8")
        dev_link = base / "usb-WCH.CN_USB_Single_Serial_0002-if00"
        dev_link.symlink_to(dev_c30d)

        # Hold the device file open in an external child process (real /proc/<pid>/fd)
        holder = subprocess.Popen(
            [
                "python3",
                "-c",
                "import sys, time; f = open(sys.argv[1], 'r+b'); print('READY', flush=True); time.sleep(30)",
                str(dev_c30d),
            ],
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            assert holder.stdout is not None
            assert holder.stdout.readline().strip() == "READY"

            env = os.environ.copy()
            env["PATH"] = f"{bin_dir}:{env['PATH']}"
            res = subprocess.run(
                [
                    "python3",
                    str(PREFLIGHT_SCRIPT),
                    "--json",
                    "--user",
                    "user2",
                    "--sys-class-net",
                    str(sys_net),
                    "--device",
                    str(dev_link),
                ],
                env=env,
                capture_output=True,
                text=True,
            )
            assert res.returncode != 0
            data = json.loads(res.stdout)
            assert data["ok"] is False
            assert data["devices"]["ok"] is False
            holders = data["devices"]["items"][0]["occupied_by"]
            assert any(h["pid"] == holder.pid for h in holders)
        finally:
            holder.terminate()
            holder.wait(timeout=5)


def test_preflight_detects_linger_no_wifi_powersave_on_and_synthetic_proc() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        bin_dir, sys_net = _make_fake_sys_tools(base / "bin", "Linger=no", "Power save: on")
        dev = base / "video0"
        dev.write_text("", encoding="utf-8")

        # Synthetic /proc tree
        proc_root = base / "proc"
        (proc_root / "4242" / "fd").mkdir(parents=True)
        (proc_root / "4242" / "comm").write_text("other_cam_app\n", encoding="utf-8")
        (proc_root / "4242" / "fd" / "7").symlink_to(dev)

        env = os.environ.copy()
        env["PATH"] = f"{bin_dir}:{env['PATH']}"
        res = subprocess.run(
            [
                "python3",
                str(PREFLIGHT_SCRIPT),
                "--json",
                "--user",
                "user2",
                "--proc-root",
                str(proc_root),
                "--sys-class-net",
                str(sys_net),
                "--device",
                str(dev),
            ],
            env=env,
            capture_output=True,
            text=True,
        )
        assert res.returncode != 0
        data = json.loads(res.stdout)
        assert data["ok"] is False
        assert data["linger"]["ok"] is False
        assert data["wifi_power_save"]["ok"] is False
        assert data["devices"]["ok"] is False
        assert data["devices"]["items"][0]["occupied_by"][0]["pid"] == 4242
        assert data["devices"]["items"][0]["occupied_by"][0]["command"] == "other_cam_app"


def test_check_md_links_detects_broken_links_and_passes_valid_repo() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        (base / "docs").mkdir()
        (base / "README.md").write_text("[OK](docs/PRESENT.md)\n[Broken](docs/MISSING.md)\n", encoding="utf-8")
        (base / "docs" / "PRESENT.md").write_text("# Present\n", encoding="utf-8")

        bad = subprocess.run(
            ["python3", str(CHECK_MD_LINKS_SCRIPT), "--repo", str(base)],
            capture_output=True,
            text=True,
        )
        assert bad.returncode != 0
        assert "MISSING.md" in bad.stdout

        (base / "README.md").write_text("[OK](docs/PRESENT.md)\n", encoding="utf-8")
        good = subprocess.run(
            ["python3", str(CHECK_MD_LINKS_SCRIPT), "--repo", str(base)],
            capture_output=True,
            text=True,
        )
        assert good.returncode == 0, good.stdout + good.stderr


def test_living_docs_exist_and_have_zero_broken_links() -> None:
    living_docs = [
        REPO_ROOT / "README.md",
        REPO_ROOT / "AGENTS.md",
        REPO_ROOT / "GLOSSARY.md",
        REPO_ROOT / "docs" / "RUNBOOK.md",
        REPO_ROOT / "docs" / "REFERENCE.md",
        REPO_ROOT / "docs" / "PHYSICAL_DEFECTS.md",
        REPO_ROOT / "docs" / "BACKLOG.md",
        REPO_ROOT / "docs" / "agents" / "coding-guide.md",
        REPO_ROOT / "docs" / "adr" / "0001-sibling-runtime-workspace-and-var-under-srv.md",
        REPO_ROOT / "docs" / "adr" / "0002-four-layer-control-hierarchy-and-bottom-safety-gate.md",
        REPO_ROOT / "docs" / "adr" / "0003-online-slam-rolling-goal-lap-navigation.md",
        REPO_ROOT / "docs" / "adr" / "0004-schema-driven-web-console-and-readonly-vlm-sidecar.md",
        REPO_ROOT / "docs" / "adr" / "0005-reeds-shepp-and-known-free-corner-reverse-maneuver.md",
    ]
    for doc in living_docs:
        assert doc.is_file(), f"Missing living doc: {doc}"

    readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
    assert "```mermaid" in readme

    res = subprocess.run(
        ["python3", str(CHECK_MD_LINKS_SCRIPT), "--repo", str(REPO_ROOT)],
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, res.stdout + res.stderr
    assert "0 ERROR" in res.stdout


def test_dockerfile_compose_and_systemd_contracts() -> None:
    dockerfile = (REPO_ROOT / "Dockerfile").read_text(encoding="utf-8")
    assert "FROM ${CUDA_IMAGE} AS runtime" in dockerfile
    assert "FROM runtime AS sim" in dockerfile
    assert "ros-jazzy-foxglove-bridge" in dockerfile
    assert "cv_bridge" not in dockerfile
    assert "gradio" not in dockerfile
    assert "/opt/venv/lib/python3.12/site-packages" in dockerfile

    # Host systemd unit must be removed in favor of pure Docker deployment.
    assert not (REPO_ROOT / "tools" / "systemd" / "r550-ros2-console.service").exists()

    compose = (REPO_ROOT / "docker-compose.yml").read_text(encoding="utf-8")
    assert "~/" not in compose
    assert "$HOME" not in compose
    assert "${HOME}" not in compose
    assert "${R550_OLLAMA_DIR:-../var/ollama}:/models/ollama" in compose
    assert "LLAMA_ARG_CACHE_RAM" in compose
    assert "OLLAMA_NUM_PARALLEL" in compose
    assert "OLLAMA_MAX_LOADED_MODELS" in compose
    assert "OLLAMA_CONTEXT_LENGTH" in compose
    assert "R550_ORIN_RUNTIME" in compose
    assert "wro_r550-ros2-racecar" not in compose

    env_example = (REPO_ROOT / ".env.example").read_text(encoding="utf-8")
    assert "CUDA_IMAGE=" in env_example
    assert "LLAMA_ARG_CACHE_RAM=0" in env_example
    assert "R550_REPO_DIR=." in env_example
    assert "R550_WS_DIR=../ws" in env_example
    assert "R550_VAR_DIR=../var" in env_example


def test_sync_and_build_runs_colcon_build() -> None:
    assert shutil.which("colcon") is not None, "Run tests inside r550-ros2:sim so colcon is available"
    with tempfile.TemporaryDirectory(prefix="r550_verify_") as tmp:
        base = Path(tmp)
        repo = base / "wro_r550-ros2-racecar"
        (repo / "tools").mkdir(parents=True)
        (repo / "tools" / "runtime_packages.txt").write_text("r550_msgs\n", encoding="utf-8")
        shutil.copy2(SYNC_SCRIPT, repo / "tools" / "sync_and_build.sh")
        shutil.copy2(REPO_ROOT / "tools" / "workspace_ops.py", repo / "tools" / "workspace_ops.py")

        pkg_dir = repo / "src" / "r550_msgs"
        pkg_dir.mkdir(parents=True)
        (pkg_dir / "package.xml").write_text(
            '<?xml version="1.0"?>\n'
            '<package format="3">\n'
            '  <name>r550_msgs</name>\n'
            '  <version>0.1.0</version>\n'
            '  <description>Test pkg</description>\n'
            '  <maintainer email="test@example.com">Test</maintainer>\n'
            '  <license>Apache-2.0</license>\n'
            '  <buildtool_depend>ament_cmake</buildtool_depend>\n'
            '  <export><build_type>ament_cmake</build_type></export>\n'
            '</package>\n',
            encoding="utf-8",
        )
        (pkg_dir / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.8)\n"
            "project(r550_msgs)\n"
            "find_package(ament_cmake REQUIRED)\n"
            "ament_package()\n",
            encoding="utf-8",
        )
        _git(repo, "init", "-b", "main")
        _git(repo, "config", "user.email", "test@example.com")
        _git(repo, "config", "user.name", "R550 Test")
        _git(repo, "add", ".")
        _git(repo, "commit", "-m", "add dummy ament_cmake pkg")

        ws = base / "ws"
        var = base / "var"
        res = _run_sync(repo, ws, var)
        assert res.returncode == 0, res.stdout + res.stderr
        assert (ws / "install" / "r550_msgs" / "share" / "r550_msgs" / "package.xml").is_file()
        info = json.loads((ws / "BUILD_INFO.json").read_text(encoding="utf-8"))
        assert info["stage_only"] is False
        assert info["packages"] == ["r550_msgs"]

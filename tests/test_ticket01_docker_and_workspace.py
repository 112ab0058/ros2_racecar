"""Black-box seam tests for Ticket 01: Pure Docker JetPack 7.2, Ollama memory lock, and dynamic sibling workspace."""

from __future__ import annotations

import ast
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_OPS = REPO_ROOT / "tools" / "workspace_ops.py"
SYNC_SCRIPT = REPO_ROOT / "tools" / "sync_and_build.sh"
RUNTIME_PKGS_FILE = REPO_ROOT / "tools" / "runtime_packages.txt"

# Ref: docs/REFERENCE.md#ENV-JETPACK
EXPECTED_CUDA_IMAGE = "nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04"

# Ref: docs/REFERENCE.md#ENV-CONFIG & docs/PHYSICAL_DEFECTS.md#PHY-13, #PHY-14
EXPECTED_OLLAMA_ENV = {
    "LLAMA_ARG_CACHE_RAM": "0",
    "OLLAMA_NUM_PARALLEL": "1",
    "OLLAMA_MAX_LOADED_MODELS": "1",
    "OLLAMA_CONTEXT_LENGTH": "2048",
}

# Ref: GLOSSARY.md (_Avoid_ synonyms that must never appear)
AVOID_GLOSSARY_TERMS = [
    "執行目錄",
    "開發工作區",
    "運動控制器",
    "AI 駕駛",
    "定點巡航",
    "離線預先建圖",
    "視覺直接控車",
    "原地旋轉脫困",
    "盲目開環倒車",
    "緊急煞車腳本",
    "統一控制台",
    "多席位搶佔式遙控頁",
    "獨立重複訂閱之第二橋接程序",
    "具控車權限之監控頁",
    "視覺語言規劃器",
]


def _compose_config(profile: str, env_overrides: dict[str, str] | None = None) -> dict:
    env = os.environ.copy()
    if env_overrides:
        env.update(env_overrides)
    res = subprocess.run(
        ["docker", "compose", "--profile", profile, "config"],
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return yaml.safe_load(res.stdout)


def test_compose_sim_profile_contract() -> None:
    cfg = _compose_config("sim")
    services = cfg["services"]
    assert "ollama" in services
    assert "r550-sim" in services
    assert "r550-orin" not in services

    ollama = services["ollama"]
    assert ollama["build"]["args"]["CUDA_IMAGE"] == EXPECTED_CUDA_IMAGE
    for key, val in EXPECTED_OLLAMA_ENV.items():
        assert str(ollama["environment"][key]) == val

    sim = services["r550-sim"]
    assert sim["build"]["args"]["CUDA_IMAGE"] == EXPECTED_CUDA_IMAGE
    assert sim["build"]["target"] == "sim"


def test_compose_orin_profile_contract() -> None:
    cfg = _compose_config("orin")
    services = cfg["services"]
    assert "ollama" in services
    assert "r550-orin" in services
    assert "r550-sim" not in services

    ollama = services["ollama"]
    for key, val in EXPECTED_OLLAMA_ENV.items():
        assert str(ollama["environment"][key]) == val

    orin = services["r550-orin"]
    assert orin["build"]["args"]["CUDA_IMAGE"] == EXPECTED_CUDA_IMAGE
    assert orin["build"]["target"] == "runtime"
    assert orin["runtime"] == "nvidia"
    assert orin["restart"] == "unless-stopped"
    assert str(orin["environment"]["R550_AUTOSTART_STACK"]).lower() == "false"


def test_compose_dynamic_sibling_mounts_via_env() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_compose_") as tmp:
        base = Path(tmp)
        custom_repo = base / "custom_repo"
        custom_ws = base / "custom_ws"
        custom_var = base / "custom_var"
        custom_ollama = base / "custom_var" / "ollama_models"
        for d in (custom_repo, custom_ws, custom_var, custom_ollama):
            d.mkdir(parents=True)

        cfg = _compose_config(
            "orin",
            env_overrides={
                "R550_REPO_DIR": str(custom_repo),
                "R550_WS_DIR": str(custom_ws),
                "R550_VAR_DIR": str(custom_var),
                "R550_OLLAMA_DIR": str(custom_ollama),
            },
        )
        orin_vols = {v["target"]: Path(v["source"]).resolve() for v in cfg["services"]["r550-orin"]["volumes"]}
        assert orin_vols["/srv/projects/repo"] == custom_repo.resolve()
        assert orin_vols["/srv/projects/ws"] == custom_ws.resolve()
        assert orin_vols["/srv/projects/var"] == custom_var.resolve()

        ollama_vols = {v["target"]: Path(v["source"]).resolve() for v in cfg["services"]["ollama"]["volumes"]}
        assert ollama_vols["/models/ollama"] == custom_ollama.resolve()


def test_systemd_removed_env_example_and_dockerfile_foxglove() -> None:
    assert not (REPO_ROOT / "tools" / "systemd" / "r550-ros2-console.service").exists()
    env_example = REPO_ROOT / ".env.example"
    assert env_example.is_file()
    env_text = env_example.read_text(encoding="utf-8")
    for required_key in (
        f"CUDA_IMAGE={EXPECTED_CUDA_IMAGE}",
        "R550_ORIN_RUNTIME=nvidia",
        "R550_REPO_DIR=.",
        "R550_WS_DIR=../ws",
        "R550_VAR_DIR=../var",
        "R550_AUTOSTART_STACK=false",
        "LLAMA_ARG_CACHE_RAM=0",
        "OLLAMA_NUM_PARALLEL=1",
        "OLLAMA_MAX_LOADED_MODELS=1",
        "OLLAMA_CONTEXT_LENGTH=2048",
    ):
        assert required_key in env_text

    dockerfile = (REPO_ROOT / "Dockerfile").read_text(encoding="utf-8")
    runtime_section, sim_section = dockerfile.split("FROM runtime AS sim", maxsplit=1)
    assert "ros-jazzy-foxglove-bridge" in runtime_section
    assert "cv_bridge" not in dockerfile
    assert "gradio" not in dockerfile
    assert sim_section


@pytest.mark.parametrize(
    "launch_rel",
    [
        "src/r550_bringup/launch/real_stack.launch.py",
        "src/r550_bringup/launch/sim_stack.launch.py",
    ],
)
def test_launch_files_expose_launch_foxglove_default_false(launch_rel: str) -> None:
    launch_path = REPO_ROOT / launch_rel
    source = launch_path.read_text(encoding="utf-8")
    tree = ast.parse(source, filename=str(launch_path))

    found_foxglove_arg = False
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "DeclareLaunchArgument":
            if node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == "launch_foxglove":
                found_foxglove_arg = True
                default_kw = [kw for kw in node.keywords if kw.arg == "default_value"]
                assert default_kw and isinstance(default_kw[0].value, ast.Constant)
                assert default_kw[0].value.value == "false"

    assert found_foxglove_arg, f"launch_foxglove DeclareLaunchArgument missing in {launch_rel}"
    assert "foxglove_bridge" in source


def test_workspace_ops_cli_blackbox_validation_and_staging() -> None:
    with tempfile.TemporaryDirectory(prefix="r550_ops_") as tmp:
        base = Path(tmp)
        repo = base / "custom_repo"
        (repo / "tools").mkdir(parents=True)
        shutil.copy2(RUNTIME_PKGS_FILE, repo / "tools" / "runtime_packages.txt")
        pkg_src = repo / "src" / "r550_msgs"
        (pkg_src / "r550_msgs").mkdir(parents=True)
        (pkg_src / "package.xml").write_text("<package><name>r550_msgs</name></package>\n", encoding="utf-8")
        sim_src = repo / "src" / "r550_sim"
        (sim_src / "r550_sim").mkdir(parents=True)
        (sim_src / "package.xml").write_text("<package><name>r550_sim</name></package>\n", encoding="utf-8")

        ws = base / "ws"
        var = base / "var"

        # Stage with --allow-missing succeeds and excludes r550_sim
        res = subprocess.run(
            [sys.executable, str(WORKSPACE_OPS), "stage", "--repo", str(repo), "--ws", str(ws), "--var", str(var), "--allow-missing"],
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, res.stderr
        assert (ws / "src" / "r550_msgs" / "package.xml").is_file()
        assert not (ws / "src" / "r550_sim").exists()
        for sub in ("certs", "config", "maps", "bags", "logs"):
            assert (var / sub).is_dir()

        # Validate rejects overlapping path
        overlap = subprocess.run(
            [sys.executable, str(WORKSPACE_OPS), "validate", "--repo", str(repo), "--ws", str(repo / "ws"), "--var", str(var)],
            capture_output=True,
            text=True,
        )
        assert overlap.returncode != 0
        assert "overlap" in overlap.stderr.lower()

        # Validate rejects ~/ path
        tilde = subprocess.run(
            [sys.executable, str(WORKSPACE_OPS), "validate", "--repo", str(repo), "--ws", "~/ros2_ws", "--var", str(var)],
            capture_output=True,
            text=True,
        )
        assert tilde.returncode != 0
        assert "forbidden" in tilde.stderr.lower()


def test_sync_and_build_binds_opt_venv_and_derives_sibling_in_wsl() -> None:
    if os.name == "nt" and shutil.which("wsl") is None:
        pytest.skip("WSL not available on Windows host")

    script_text = SYNC_SCRIPT.read_text(encoding="utf-8")
    assert 'WS_DIR="${WS_DIR:-${SIBLING_ROOT}/ws}"' in script_text
    assert 'VAR_DIR="${VAR_DIR:-${SIBLING_ROOT}/var}"' in script_text
    assert 'PYTHON_BIN="/opt/venv/bin/python3"' in script_text
    assert "-DPython3_EXECUTABLE=${PYTHON_BIN}" in script_text


def test_ticket01_files_have_ref_annotations_and_no_avoid_terms() -> None:
    checked_files = [
        REPO_ROOT / "Dockerfile",
        REPO_ROOT / "docker-compose.yml",
        REPO_ROOT / ".env.example",
        REPO_ROOT / "tools" / "sync_and_build.sh",
        REPO_ROOT / "tools" / "workspace_ops.py",
        REPO_ROOT / "tools" / "docker" / "entrypoint.sh",
        REPO_ROOT / "src" / "r550_bringup" / "launch" / "real_stack.launch.py",
        REPO_ROOT / "src" / "r550_bringup" / "launch" / "sim_stack.launch.py",
    ]
    for path in checked_files:
        text = path.read_text(encoding="utf-8")
        for avoid in AVOID_GLOSSARY_TERMS:
            assert avoid not in text, f"Forbidden glossary _Avoid_ term {avoid!r} found in {path}"

    for ref_required in (
        REPO_ROOT / "Dockerfile",
        REPO_ROOT / "docker-compose.yml",
        REPO_ROOT / ".env.example",
        REPO_ROOT / "tools" / "sync_and_build.sh",
        REPO_ROOT / "tools" / "workspace_ops.py",
        REPO_ROOT / "tools" / "docker" / "entrypoint.sh",
    ):
        text = ref_required.read_text(encoding="utf-8")
        assert "# Ref: docs/REFERENCE.md#" in text or "# Ref: docs/PHYSICAL_DEFECTS.md#" in text, (
            f"Missing # Ref: annotation in {ref_required}"
        )

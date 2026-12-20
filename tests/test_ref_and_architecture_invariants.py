"""Repo-wide black-box invariants for # Ref: anchors, constants, glossary, and package isolation."""

from __future__ import annotations

import ast
from pathlib import Path
import re

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
TOOLS_DIR = REPO_ROOT / "tools"
TESTS_DIR = REPO_ROOT / "tests"
REFERENCE_MD = REPO_ROOT / "docs" / "REFERENCE.md"
PHYSICAL_DEFECTS_MD = REPO_ROOT / "docs" / "PHYSICAL_DEFECTS.md"
GLOSSARY_MD = REPO_ROOT / "GLOSSARY.md"

REF_SCAN_EXTENSIONS = {".py", ".yaml", ".yml", ".urdf", ".sdf", ".sh"}
REF_SCAN_EXACT_NAMES = {"Dockerfile", ".env.example"}
GLOSSARY_SCAN_EXTENSIONS = {
    ".py",
    ".yaml",
    ".yml",
    ".html",
    ".js",
    ".css",
    ".xml",
    ".urdf",
    ".sdf",
    ".md",
    ".txt",
}

REF_PATTERN = re.compile(
    r"Ref:\s*(docs/(?:REFERENCE|PHYSICAL_DEFECTS)\.md)#([A-Za-z0-9_-]+)"
)
REF_PREFIX_PATTERN = re.compile(r"Ref:\s*(\S+)")


def _extract_top_level_constant(rel_path: str, name: str):
    """Extract a top-level constant literal from a Python file under src/ via AST."""
    file_path = SRC_DIR / rel_path
    tree = ast.parse(file_path.read_text(encoding="utf-8"), filename=str(file_path))
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == name:
                    return ast.literal_eval(node.value)
        elif isinstance(node, ast.AnnAssign):
            if (
                isinstance(node.target, ast.Name)
                and node.target.id == name
                and node.value is not None
            ):
                return ast.literal_eval(node.value)
    raise AssertionError(f"Constant {name!r} not found at top level of {rel_path}")


def _extract_doc_anchors(doc_path: Path) -> set[str]:
    """Extract explicit `#ID` section anchors from a Markdown reference doc."""
    text = doc_path.read_text(encoding="utf-8")
    # Headings use `### \`#HW-GEOM\`` or `### \`#PHY-01\``
    return set(re.findall(r"^#{1,6}\s+`#([A-Za-z0-9_-]+)`", text, flags=re.MULTILINE))


def _iter_ref_scan_files() -> list[Path]:
    """Collect all .py/.yaml/.yml/.urdf/.sdf/.sh/Dockerfile/.env.example under src/, tools/, and root."""
    files: list[Path] = []
    for base in (SRC_DIR, TOOLS_DIR):
        if not base.exists():
            continue
        for path in base.rglob("*"):
            if not path.is_file():
                continue
            if "__pycache__" in path.parts:
                continue
            if path.suffix in REF_SCAN_EXTENSIONS or path.name in REF_SCAN_EXACT_NAMES:
                files.append(path)
    for path in REPO_ROOT.iterdir():
        if not path.is_file():
            continue
        if path.suffix in REF_SCAN_EXTENSIONS or path.name in REF_SCAN_EXACT_NAMES:
            files.append(path)
    return sorted(set(files))


def _parse_avoid_terms() -> list[str]:
    """Extract all `_Avoid_` terms from GLOSSARY.md."""
    text = GLOSSARY_MD.read_text(encoding="utf-8")
    terms: list[str] = []
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped.startswith("_Avoid_:"):
            continue
        payload = stripped.split(":", 1)[1]
        for raw_term in re.split(r"[,、]", payload):
            term = raw_term.strip()
            if term:
                terms.append(term)
    assert terms, "Expected at least one _Avoid_ term in GLOSSARY.md"
    return terms


def test_ref_anchors_are_valid_in_authoritative_docs() -> None:
    """Every `Ref: docs/REFERENCE.md#<ID>` and `Ref: docs/PHYSICAL_DEFECTS.md#PHY-xx` must exist."""
    ref_anchors = _extract_doc_anchors(REFERENCE_MD)
    phy_anchors = _extract_doc_anchors(PHYSICAL_DEFECTS_MD)
    assert ref_anchors, "No anchors found in docs/REFERENCE.md"
    assert phy_anchors, "No anchors found in docs/PHYSICAL_DEFECTS.md"

    valid_by_doc = {
        "docs/REFERENCE.md": ref_anchors,
        "docs/PHYSICAL_DEFECTS.md": phy_anchors,
    }

    total_refs = 0
    invalid_refs: list[str] = []

    for path in _iter_ref_scan_files():
        text = path.read_text(encoding="utf-8")
        for lineno, line in enumerate(text.splitlines(), start=1):
            for match in REF_PATTERN.finditer(line):
                total_refs += 1
                doc_rel, anchor = match.group(1), match.group(2)
                if doc_rel == "docs/PHYSICAL_DEFECTS.md" and not re.fullmatch(
                    r"PHY-\d+", anchor
                ):
                    invalid_refs.append(
                        f"{path.relative_to(REPO_ROOT)}:{lineno}: invalid PHY anchor #{anchor}"
                    )
                elif anchor not in valid_by_doc[doc_rel]:
                    invalid_refs.append(
                        f"{path.relative_to(REPO_ROOT)}:{lineno}: unknown anchor {doc_rel}#{anchor}"
                    )
            for match in REF_PREFIX_PATTERN.finditer(line):
                target = match.group(1)
                if (
                    "REFERENCE.md" in target or "PHYSICAL_DEFECTS.md" in target
                ) and not REF_PATTERN.search(f"Ref: {target}"):
                    invalid_refs.append(
                        f"{path.relative_to(REPO_ROOT)}:{lineno}: malformed Ref target {target}"
                    )

    assert total_refs > 0, "Expected at least one Ref: annotation across repo"
    assert not invalid_refs, "Invalid # Ref: anchors found:\n" + "\n".join(invalid_refs)


def test_key_physical_and_env_constants_match_docs() -> None:
    """Key physical and environment constants in code must match docs/REFERENCE.md and docs/PHYSICAL_DEFECTS.md."""
    ref_text = REFERENCE_MD.read_text(encoding="utf-8")
    phy_text = PHYSICAL_DEFECTS_MD.read_text(encoding="utf-8")

    rear_axle_offset = _extract_top_level_constant(
        "r550_mission/r550_mission/rolling_goal.py", "REAR_AXLE_TO_CHASSIS_CENTER_M"
    )
    vlm_timeout = _extract_top_level_constant(
        "r550_vlm/r550_vlm/openai_client.py", "ORIN_VLM_COLD_LOAD_TIMEOUT_SEC"
    )
    range_offset = _extract_top_level_constant(
        "r550_lidar/r550_lidar/protocol.py", "DEFAULT_RANGE_OFFSET_M"
    )
    min_turn_left = _extract_top_level_constant(
        "r550_base/r550_base/safety_gate.py", "DEFAULT_MIN_TURN_RADIUS_LEFT_M"
    )
    min_turn_right = _extract_top_level_constant(
        "r550_base/r550_base/safety_gate.py", "DEFAULT_MIN_TURN_RADIUS_RIGHT_M"
    )
    half_width_floor = _extract_top_level_constant(
        "r550_mission/r550_mission/rolling_goal.py", "CHASSIS_HALF_WIDTH_FLOOR_M"
    )
    monitor_port = _extract_top_level_constant(
        "r550_web/r550_web/server.py", "DEFAULT_MONITOR_PORT"
    )

    assert rear_axle_offset == pytest.approx(0.1045, abs=1e-9)
    assert "REAR_AXLE_TO_CHASSIS_CENTER_M" in ref_text and "0.1045" in ref_text
    assert "REAR_AXLE_TO_CHASSIS_CENTER_M = 0.1045" in phy_text

    assert vlm_timeout == pytest.approx(300.0, abs=1e-9)
    assert "ORIN_VLM_COLD_LOAD_TIMEOUT_SEC = 300.0" in phy_text

    assert range_offset == pytest.approx(0.036, abs=1e-9)
    assert "0.036 m" in ref_text
    assert "N10P_RANGE_BIAS_M = 0.036" in phy_text

    assert min_turn_left == pytest.approx(0.315, abs=1e-9)
    assert "0.315 m" in ref_text
    assert "MIN_TURN_RADIUS_LEFT = 0.315" in phy_text

    assert min_turn_right == pytest.approx(0.35, abs=1e-9)
    assert "0.35 m" in ref_text
    assert "RIGHT = 0.35" in phy_text

    assert half_width_floor == pytest.approx(0.13, abs=1e-9)
    assert "0.13 m" in ref_text
    assert "0.13 m" in phy_text

    assert monitor_port == 9444
    assert "9444" in ref_text


def test_zero_avoid_glossary_terms_in_src() -> None:
    """No _Avoid_ glossary terms may appear anywhere under src/."""
    avoid_terms = _parse_avoid_terms()
    violations: list[str] = []

    for path in sorted(SRC_DIR.rglob("*")):
        if not path.is_file() or "__pycache__" in path.parts:
            continue
        # Exclude test/ directories inside packages, since seam tests list _Avoid_ terms to assert against.
        if "test" in path.relative_to(SRC_DIR).parts:
            continue
        if path.suffix not in GLOSSARY_SCAN_EXTENSIONS:
            continue
        text = path.read_text(encoding="utf-8")
        for lineno, line in enumerate(text.splitlines(), start=1):
            for term in avoid_terms:
                if term in line:
                    violations.append(
                        f"{path.relative_to(REPO_ROOT)}:{lineno}: forbidden term {term!r}"
                    )

    assert not violations, "Found _Avoid_ glossary terms in src/:\n" + "\n".join(violations)


def test_zero_cross_package_internal_imports() -> None:
    """Packages under src/<pkg>/ (excluding test/) must only import themselves or r550_msgs."""
    pkg_dirs = [p for p in sorted(SRC_DIR.iterdir()) if p.is_dir() and p.name.startswith("r550_")]
    assert pkg_dirs, "No r550_* packages found under src/"

    violations: list[str] = []
    for pkg_dir in pkg_dirs:
        pkg_name = pkg_dir.name
        for py_file in sorted(pkg_dir.rglob("*.py")):
            if "__pycache__" in py_file.parts or "test" in py_file.relative_to(pkg_dir).parts:
                continue
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        top = alias.name.split(".", 1)[0]
                        if top.startswith("r550_") and top not in {pkg_name, "r550_msgs"}:
                            violations.append(
                                f"{py_file.relative_to(REPO_ROOT)}:{node.lineno}: import {alias.name}"
                            )
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    top = node.module.split(".", 1)[0]
                    if top.startswith("r550_") and top not in {pkg_name, "r550_msgs"}:
                        violations.append(
                            f"{py_file.relative_to(REPO_ROOT)}:{node.lineno}: from {node.module} import ..."
                        )

    assert not violations, "Cross-package internal imports found:\n" + "\n".join(violations)


def test_zero_cv_bridge_or_gradio_imports() -> None:
    """Neither cv_bridge nor gradio may be imported anywhere in src/ or tests/."""
    forbidden = {"cv_bridge", "gradio"}
    violations: list[str] = []

    for base in (SRC_DIR, TESTS_DIR):
        for py_file in sorted(base.rglob("*.py")):
            if "__pycache__" in py_file.parts:
                continue
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        top = alias.name.split(".", 1)[0]
                        if top in forbidden:
                            violations.append(
                                f"{py_file.relative_to(REPO_ROOT)}:{node.lineno}: import {alias.name}"
                            )
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    top = node.module.split(".", 1)[0]
                    if top in forbidden:
                        violations.append(
                            f"{py_file.relative_to(REPO_ROOT)}:{node.lineno}: from {node.module} import ..."
                        )

    assert not violations, "Forbidden cv_bridge/gradio imports found:\n" + "\n".join(violations)

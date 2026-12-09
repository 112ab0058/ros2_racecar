"""Tests for hardware preflight, process-group stack lifecycle, map/bag export, and dynamic schema registry."""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
import yaml

from r550_web.schema_registry import OverridesStore, SchemaRegistry
from r550_web.stack_manager import StackManager, read_build_info


def _is_pid_alive(pid: int) -> bool:
    stat_file = Path(f"/proc/{pid}/stat")
    if stat_file.is_file():
        text = stat_file.read_text(encoding="utf-8", errors="replace")
        rparen = text.rfind(")")
        if rparen != -1:
            fields = text[rparen + 2 :].split()
            if fields and fields[0] == "Z":
                return False
        return True
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def test_preflight_blocks_occupied_device_and_stop_kills_process_group(tmp_path: Path) -> None:
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir()
    (ws_dir / "BUILD_INFO.json").write_text(
        json.dumps({"branch": "feat/m3b-web", "commit": "abc1234", "dirty": False}),
        encoding="utf-8",
    )

    fake_dev = tmp_path / "fake_serial_0002"
    fake_dev.write_text("", encoding="utf-8")

    # Start an external process holding fake_dev open (observed via real /proc)
    holder = subprocess.Popen(
        [
            sys.executable,
            "-c",
            (
                "import sys, time; "
                f"f = open({str(fake_dev)!r}, 'r'); "
                "sys.stdout.write('READY\\n'); sys.stdout.flush(); "
                "time.sleep(30)"
            ),
        ],
        stdout=subprocess.PIPE,
        text=True,
    )
    try:
        assert holder.stdout is not None
        assert holder.stdout.readline().strip() == "READY"

        pid_file = tmp_path / "grandchild.pid"
        launch_cmd = [
            sys.executable,
            "-c",
            (
                "import os, pathlib, subprocess, sys, time; "
                "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)']); "
                f"pathlib.Path({str(pid_file)!r}).write_text(str(child.pid)); "
                "time.sleep(30)"
            ),
        ]

        mgr = StackManager(
            ws_dir=ws_dir,
            var_dir=var_dir,
            launch_cmd=launch_cmd,
            devices=[str(fake_dev)],
            proc_root=Path("/proc"),
            sys_class_net=tmp_path / "empty_net",
            sim_mode=False,
        )

        info = read_build_info(ws_dir)
        assert info["available"] is True
        assert info["commit"] == "abc1234"

        # Occupied device MUST block stack start
        res = mgr.start_stack()
        assert res["ok"] is False
        assert res["error"] == "device_occupied"
        assert str(fake_dev) in res["message"]
        assert mgr.is_running() is False
    finally:
        holder.terminate()
        holder.wait(timeout=3.0)

    # Now device is free -> start succeeds and stop terminates entire process group
    res = mgr.start_stack()
    assert res["ok"] is True
    assert mgr.is_running() is True

    deadline = time.monotonic() + 3.0
    while not pid_file.is_file() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert pid_file.is_file()
    grandchild_pid = int(pid_file.read_text(encoding="utf-8").strip())
    assert _is_pid_alive(grandchild_pid) is True

    stop_res = mgr.stop_stack(timeout_sec=3.0)
    assert stop_res["ok"] is True
    assert mgr.is_running() is False
    time.sleep(0.1)
    assert _is_pid_alive(grandchild_pid) is False


def test_map_export_and_bag_recording_lifecycle(tmp_path: Path) -> None:
    ws_dir = tmp_path / "ws"
    var_dir = tmp_path / "var"
    ws_dir.mkdir()

    mgr = StackManager(
        ws_dir=ws_dir,
        var_dir=var_dir,
        launch_cmd=[sys.executable, "-c", "import time; time.sleep(10)"],
        bag_cmd_builder=lambda bag_dir, topics: [
            sys.executable,
            "-c",
            (
                "import pathlib, signal, sys, time; "
                f"d = pathlib.Path({str(bag_dir)!r}); d.mkdir(parents=True, exist_ok=True); "
                "(d / 'recording.mcap').write_bytes(b'MCAP'); "
                "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
                "time.sleep(30)"
            ),
        ],
        sim_mode=True,
    )

    grid = {
        "width": 4,
        "height": 3,
        "resolution": 0.05,
        "origin_x": -0.1,
        "origin_y": -0.05,
        "data": [0, 100, -1, 0, 0, 0, 100, 0, -1, 0, 0, 100],
    }
    exported = mgr.export_map(name="track_test", grid=grid)
    pgm = Path(exported["pgm_path"])
    yml = Path(exported["yaml_path"])
    assert pgm.is_file()
    assert yml.is_file()
    meta = yaml.safe_load(yml.read_text(encoding="utf-8"))
    assert meta["resolution"] == pytest.approx(0.05)
    assert meta["origin"] == pytest.approx([-0.1, -0.05, 0.0])
    assert any(item["name"] == "track_test" for item in mgr.list_maps())

    rec = mgr.start_recording(name="lap_run_1")
    assert rec["ok"] is True
    assert mgr.is_recording() is True
    time.sleep(0.2)
    stop_rec = mgr.stop_recording(timeout_sec=3.0)
    assert stop_rec["ok"] is True
    assert mgr.is_recording() is False
    assert any(b["name"] == "lap_run_1" for b in mgr.list_bags())


def test_dynamic_schema_discovery_ros_apply_save_and_reset(tmp_path: Path) -> None:
    extra_dir = tmp_path / "schemas"
    fake_pkg = extra_dir / "r550_hsv_fake"
    fake_pkg.mkdir(parents=True)
    (fake_pkg / "settings_schema.yaml").write_text(
        """
group_id: hsv_fake
title: "HSV 偵測擴充"
node: "/r550_hsv_test_node"
preview_image_topic: "/hsv/debug/compressed"
fields:
  - name: hue_min
    label: "Hue Min"
    type: slider
    min: 0
    max: 179
    step: 1
  - name: enabled
    label: "啟用"
    type: boolean
""".strip()
        + "\n",
        encoding="utf-8",
    )

    var_dir = tmp_path / "var"
    registry = SchemaRegistry(var_dir=var_dir, extra_dirs=[extra_dir], use_ament_index=False)
    groups = registry.discover()
    assert len(groups) == 1
    assert groups[0]["group_id"] == "hsv_fake"
    assert groups[0]["preview_image_topic"] == "/hsv/debug/compressed"

    # Spin a real ROS 2 node with those parameters and apply/get via ROS 2 services
    rclpy.init()
    try:
        target = Node("r550_hsv_test_node")
        target.declare_parameter("hue_min", 10)
        target.declare_parameter("enabled", False)

        client_node = Node("r550_web_schema_test_client")
        executor = SingleThreadedExecutor()
        executor.add_node(target)
        executor.add_node(client_node)

        import threading

        spin_stop = threading.Event()

        def _spin() -> None:
            while not spin_stop.is_set():
                executor.spin_once(timeout_sec=0.02)

        t = threading.Thread(target=_spin, daemon=True)
        t.start()
        try:
            apply_res = registry.apply_parameters(
                client_node,
                "/r550_hsv_test_node",
                {"hue_min": 42, "enabled": True},
                timeout_sec=2.0,
            )
            assert apply_res["ok"] is True
            assert target.get_parameter("hue_min").value == 42
            assert target.get_parameter("enabled").value is True

            live = registry.get_parameters(
                client_node,
                "/r550_hsv_test_node",
                ["hue_min", "enabled"],
                timeout_sec=2.0,
            )
            assert live == {"hue_min": 42, "enabled": True}

            # Save Default -> persists to <var>/config/overrides.yaml
            save_res = registry.save_group_parameters(
                client_node, "/r550_hsv_test_node", {"hue_min": 42, "enabled": True}
            )
            assert save_res["ok"] is True
            store = OverridesStore(var_dir)
            loaded = store.load()
            assert loaded["/r550_hsv_test_node"] == {"hue_min": 42, "enabled": True}

            # Reset to Factory -> removes node entry AND restores live ROS params to initial defaults
            reset_res = registry.reset_parameters(client_node, "/r550_hsv_test_node")
            assert reset_res["ok"] is True
            assert reset_res["removed"] is True
            assert "/r550_hsv_test_node" not in store.load()
            assert target.get_parameter("hue_min").value == 10
            assert target.get_parameter("enabled").value is False
        finally:
            spin_stop.set()
            t.join(timeout=2.0)
            executor.shutdown()
            client_node.destroy_node()
            target.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_real_r550_hsv_schema_is_discovered_with_preview(tmp_path: Path) -> None:
    """The :9443 console discovers r550_hsv without any r550_web code change."""
    registry = SchemaRegistry(var_dir=tmp_path, use_ament_index=True)
    groups = {group["group_id"]: group for group in registry.discover()}
    assert "hsv" in groups
    group = groups["hsv"]
    assert group["package"] == "r550_hsv"
    assert group["node"] == "/r550_hsv"
    assert group["preview_image_topic"] == "/hsv/debug/compressed"
    field_names = {field["name"] for field in group["fields"]}
    assert {"red_hue2_min", "red_hue2_max", "green_min_area_px", "pink_val_max"} <= field_names


def test_schema_groups_sync_nodes_and_sim_node_fallback(tmp_path: Path) -> None:
    extra_dir = tmp_path / "schemas"
    nav_dir = extra_dir / "fake_nav"
    base_dir = extra_dir / "fake_base"
    nav_dir.mkdir(parents=True)
    base_dir.mkdir(parents=True)

    (nav_dir / "settings_schema.yaml").write_text(
        """
groups:
  - group_id: nav_ctrl
    title: "Ctrl"
    node: "/fake_ctrl"
    fields:
      - name: vel
        label: "Vel"
        type: number
        default: 0.28
  - group_id: nav_cm
    title: "Costmap"
    node: "/fake_local_cm"
    sync_nodes:
      - "/fake_global_cm"
    fields:
      - name: inflation
        label: "Inflation"
        type: number
        default: 0.28
""".strip()
        + "\n",
        encoding="utf-8",
    )
    (base_dir / "settings_schema.yaml").write_text(
        """
group_id: base_safety
title: "Base"
node: "/r550_base"
sim_node: "/safety_gate_node"
fields:
  - name: max_vx
    label: "Max Vx"
    type: number
    default: 0.30
""".strip()
        + "\n",
        encoding="utf-8",
    )

    var_dir = tmp_path / "var"
    registry = SchemaRegistry(var_dir=var_dir, extra_dirs=[extra_dir], use_ament_index=False)
    groups = registry.discover()
    assert [g["group_id"] for g in groups] == ["base_safety", "nav_ctrl", "nav_cm"]

    rclpy.init()
    try:
        local_cm = Node("fake_local_cm")
        local_cm.declare_parameter("inflation", 0.28)
        global_cm = Node("fake_global_cm")
        global_cm.declare_parameter("inflation", 0.28)
        sim_gate = Node("safety_gate_node")
        sim_gate.declare_parameter("max_vx", 0.30)
        client_node = Node("schema_group_client")

        executor = SingleThreadedExecutor()
        for n in (local_cm, global_cm, sim_gate, client_node):
            executor.add_node(n)

        import threading

        spin_stop = threading.Event()

        def _spin() -> None:
            while not spin_stop.is_set():
                executor.spin_once(timeout_sec=0.02)

        t = threading.Thread(target=_spin, daemon=True)
        t.start()
        try:
            # Wait briefly for graph discovery
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                names = {name for name, _ in client_node.get_node_names_and_namespaces()}
                if {"fake_local_cm", "fake_global_cm", "safety_gate_node"}.issubset(names):
                    break
                time.sleep(0.02)

            enriched = {g["group_id"]: g for g in registry.enriched_schemas(client_node)}
            assert enriched["base_safety"]["node"] == "/safety_gate_node"
            assert enriched["base_safety"]["node_online"] is True

            # Apply via /r550_base resolves to /safety_gate_node in sim
            res_base = registry.apply_group_parameters(client_node, "/r550_base", {"max_vx": 0.22})
            assert res_base["ok"] is True
            assert sim_gate.get_parameter("max_vx").value == pytest.approx(0.22)

            # Save/apply on nav_cm mirrors to /fake_global_cm
            save_cm = registry.save_group_parameters(
                client_node, "/fake_local_cm", {"inflation": 0.34}
            )
            assert save_cm["ok"] is True
            assert local_cm.get_parameter("inflation").value == pytest.approx(0.34)
            assert global_cm.get_parameter("inflation").value == pytest.approx(0.34)
            saved = registry.overrides.load()
            assert saved["/fake_local_cm"]["inflation"] == pytest.approx(0.34)
            assert saved["/fake_global_cm"]["inflation"] == pytest.approx(0.34)

            # Reset restores both local & global costmap and clears overrides
            rst_cm = registry.reset_parameters(client_node, "/fake_local_cm")
            assert rst_cm["ok"] is True
            assert local_cm.get_parameter("inflation").value == pytest.approx(0.28)
            assert global_cm.get_parameter("inflation").value == pytest.approx(0.28)
            assert "/fake_local_cm" not in registry.overrides.load()
            assert "/fake_global_cm" not in registry.overrides.load()
        finally:
            spin_stop.set()
            t.join(timeout=2.0)
            executor.shutdown()
            for n in (client_node, sim_gate, global_cm, local_cm):
                n.destroy_node()
    finally:
        rclpy.try_shutdown()

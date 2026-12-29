import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from recontwin.adapters.base import ScanFreshnessGate
from recontwin.adapters.cyberwave_adapter import (
    check_asset_mujoco_compatible,
    clamp_velocity,
    extract_pose_from_view,
    get_robot_profile,
)
from recontwin.cli import main as cli_main
from recontwin.models import Pose3D


def test_freshness_gate_rejects_duplicate_stale_and_skewed() -> None:
    gate = ScanFreshnessGate(max_pose_skew_s=0.25, max_scan_age_s=1.5)
    pts = np.array([[1.0, 0.2, 0.3], [1.5, -0.3, 0.4]], dtype=np.float32)
    pose_t1 = Pose3D(position=(0.0, 0.0, 0.45), timestamp=10.0)

    clean, reason = gate.check(pts, timestamp=10.05, pose=pose_t1, seq=1, now_timestamp=10.1)
    assert clean is not None and reason == "ok"

    # Duplicate point cloud rejected
    clean, reason = gate.check(pts, timestamp=10.15, pose=Pose3D((0.1, 0.0, 0.45), timestamp=10.1), seq=2, now_timestamp=10.2)
    assert clean is None and reason == "duplicate_cloud"

    # Non-monotonic timestamp rejected
    pts2 = pts + np.array([0.2, 0.0, 0.0], dtype=np.float32)
    clean, reason = gate.check(pts2, timestamp=10.02, pose=pose_t1, seq=3, now_timestamp=10.3)
    assert clean is None and reason == "non_monotonic_timestamp"

    # Excessive pose skew rejected (>0.25 s)
    clean, reason = gate.check(pts2, timestamp=10.8, pose=pose_t1, seq=4, now_timestamp=10.9)
    assert clean is None and reason.startswith("pose_skew_")

    # Missing pose rejected
    clean, reason = gate.check(pts2, timestamp=10.9, pose=None, seq=5, now_timestamp=11.0)
    assert clean is None and reason == "missing_pose"

    assert gate.accepted == 1
    assert gate.duplicate_dropped == 1
    assert gate.stale_dropped == 1
    assert gate.pose_skew_dropped == 2


def test_phase0_poseview_and_asset_guards() -> None:
    # Matches verified Phase 0 PoseView(v0) structure where .position is None
    # and .pose.position holds live Vector3d, and methods require ()
    pose_v0 = SimpleNamespace(
        position=None,
        orientation=None,
        pose=SimpleNamespace(
            position=SimpleNamespace(x=-0.0125, y=-1.39e-5, z=0.3182),
            orientation=SimpleNamespace(x=0.0, y=0.0008, z=0.0, w=0.9999),
        ),
        frame_id=lambda: "world",
        translation_dict=lambda: None,
        orientation_dict=lambda: None,
    )
    parsed = extract_pose_from_view(pose_v0, timestamp=42.0)
    assert parsed is not None
    assert np.allclose(parsed.position, [-0.0125, -1.39e-5, 0.3182], atol=1e-6)
    assert parsed.frame_id == "world"

    # Empty v1 PoseView(pose=None) must return None (never fabricate zero pose)
    pose_v1_empty = SimpleNamespace(position=None, orientation=None, pose=None, frame_id=lambda: "")
    assert extract_pose_from_view(pose_v1_empty) is None

    # Verified MuJoCo compatibility trap
    ok_go2, _ = check_asset_mujoco_compatible({"supported_simulation_backends": ["playground", "mujoco", "isaac"]})
    ok_epal, _ = check_asset_mujoco_compatible({"supported_simulation_backends": ["playground", "mujoco"]})
    ok_box, backends = check_asset_mujoco_compatible({"supported_simulation_backends": ["playground"]})
    assert ok_go2 is True
    assert ok_epal is True
    assert ok_box is False and backends == ["playground"]

    # Robot profile swap & signed velocity clamping
    assert get_robot_profile("unitree/go2").lidar_sensor_id == "lidar_4d"
    assert get_robot_profile("waveshare/ugv-beast").lidar_sensor_id == "lidar_2d"
    assert clamp_velocity(-2.5, 0.8) == -0.8
    assert clamp_velocity(2.5, 0.8) == 0.8


def test_cyberwave_adapter_preflight_dict_and_stop_contract() -> None:
    import pytest
    from cyberwave.twin.sensors.lidar import LidarSensorHandle  # noqa: F401
    from recontwin.adapters.cyberwave_adapter import CyberwaveAdapter

    stopped: list[tuple[str, str]] = []

    class FakeSims:
        def preflight(self, env_id: str, backend: str = "mujoco") -> dict:
            return {"eligible": False, "blocking_assets": ["cyberwave/generic-box"]}

        def list(self, env_id: str) -> list[dict]:
            return [{"uuid": "sim-123", "status": "running"}]

        def stop(self, env_id: str, sim_id: str) -> None:
            stopped.append((env_id, sim_id))

    adapter = CyberwaveAdapter(
        environment_id="env-1",
        twin_uuid="twin-1",
        runtime_mode="simulation",
        api_key="dummy-not-used",
    )
    adapter._cw = SimpleNamespace(
        environments=SimpleNamespace(simulations=FakeSims()),
        disconnect=lambda: None,
    )
    with pytest.raises(RuntimeError, match="generic-box"):
        adapter._verify_environment_assets()

    adapter._started_sim = True
    adapter._sim = "sim-123"
    adapter.close()
    assert stopped == [("env-1", "sim-123")]


def test_cli_demo_offline_generates_all_artifacts(tmp_path: Path) -> None:
    out_dir = tmp_path / "demo_offline"
    rc = cli_main(["demo-offline", "--out", str(out_dir)])
    assert rc == 0

    for name in ("baseline.ply", "patrol.ply", "added.ply", "removed.ply", "anomalies.json", "metrics.json", "overview.png", "report.html"):
        artifact = out_dir / name
        assert artifact.exists(), f"Missing artifact: {name}"
        assert artifact.stat().st_size > 0, f"Empty artifact: {name}"

    metrics = json.loads((out_dir / "metrics.json").read_text(encoding="utf-8"))
    assert metrics["added_count"] == 1
    assert metrics["removed_count"] == 1
    assert metrics["compression_ratio"] > 1.0
    assert metrics["nan_dropped"] >= 1

    html_text = (out_dir / "report.html").read_text(encoding="utf-8")
    assert "http://" not in html_text and "https://" not in html_text
    assert "ANOM-001" in html_text

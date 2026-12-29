"""Offline .npz replay adapter for zero-credit Cloud VM tests and demos."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from recontwin.adapters.base import ScanFreshnessGate
from recontwin.models import AnomalyCluster, Pose3D, ScanPacket


class ReplayAdapter:
    """Replays recorded or synthetic multi-scan .npz fixtures through ScanFreshnessGate."""

    def __init__(
        self,
        fixture_path: str | Path,
        max_pose_skew_s: float = 0.25,
        max_scan_age_s: float = 1e9,
        min_range_m: float = 0.05,
        max_range_m: float = 30.0,
    ) -> None:
        self.fixture_path = Path(fixture_path)
        self.gate = ScanFreshnessGate(
            max_pose_skew_s=max_pose_skew_s,
            max_scan_age_s=max_scan_age_s,
            min_range_m=min_range_m,
            max_range_m=max_range_m,
        )
        self.scans: list[ScanPacket] = []
        self._index: int = 0
        self._started: bool = False
        self._last_pose: Pose3D | None = None
        self._last_rgb: np.ndarray | None = None
        self.alerts: list[dict[str, Any]] = []
        self.uploads: list[dict[str, Any]] = []
        self.metadata: dict[str, Any] = {}

    def start(self) -> None:
        if not self.fixture_path.exists():
            raise FileNotFoundError(f"Fixture not found: {self.fixture_path}")

        with np.load(self.fixture_path, allow_pickle=False) as data:
            n_scans = int(data["scan_count"][0])
            in_world = bool(data["in_world_frame"][0]) if "in_world_frame" in data else False
            sensor_offset = (
                tuple(float(v) for v in data["sensor_offset_xyz"])
                if "sensor_offset_xyz" in data
                else (0.0, 0.0, -0.15)
            )
            poses_pos = data["poses_position"]
            poses_ori = data["poses_orientation_xyzw"]
            poses_ts = data["poses_timestamp"]
            scan_ts = data["scan_timestamps"]
            scan_seqs = data["scan_seqs"] if "scan_seqs" in data else np.arange(n_scans, dtype=np.int64)
            rgb_frames = data["rgb_frames"] if "rgb_frames" in data else None

            if "scene_name" in data:
                self.metadata["scene_name"] = str(data["scene_name"][0])

            scans: list[ScanPacket] = []
            for i in range(n_scans):
                pts = data[f"scan_{i}"]
                pose = Pose3D(
                    position=(float(poses_pos[i, 0]), float(poses_pos[i, 1]), float(poses_pos[i, 2])),
                    orientation_xyzw=(
                        float(poses_ori[i, 0]),
                        float(poses_ori[i, 1]),
                        float(poses_ori[i, 2]),
                        float(poses_ori[i, 3]),
                    ),
                    timestamp=float(poses_ts[i]),
                    frame_id="world",
                )
                rgb = rgb_frames[i] if rgb_frames is not None else None
                scans.append(
                    ScanPacket(
                        points_xyz=np.asarray(pts, dtype=np.float32),
                        pose=pose,
                        seq=int(scan_seqs[i]),
                        timestamp=float(scan_ts[i]),
                        source="replay",
                        sensor_offset_xyz=(sensor_offset[0], sensor_offset[1], sensor_offset[2]),
                        in_world_frame=in_world,
                        rgb_frame=rgb,
                    )
                )

        self.scans = scans
        self._index = 0
        self._started = True

    def get_pose(self) -> Pose3D | None:
        return self._last_pose

    def wait_fresh_scan(self, timeout_s: float = 5.0) -> ScanPacket | None:
        del timeout_s
        if not self._started:
            self.start()
        while self._index < len(self.scans):
            raw_scan = self.scans[self._index]
            self._index += 1
            clean, reason = self.gate.check(
                raw_scan.points_xyz,
                timestamp=raw_scan.timestamp,
                pose=raw_scan.pose,
                seq=raw_scan.seq,
            )
            if clean is None or reason != "ok":
                continue
            self._last_pose = raw_scan.pose
            self._last_rgb = raw_scan.rgb_frame
            return ScanPacket(
                points_xyz=clean,
                pose=raw_scan.pose,
                seq=raw_scan.seq,
                timestamp=raw_scan.timestamp,
                source=raw_scan.source,
                sensor_offset_xyz=raw_scan.sensor_offset_xyz,
                sensor_offset_xyzw=raw_scan.sensor_offset_xyzw,
                in_world_frame=raw_scan.in_world_frame,
                rgb_frame=raw_scan.rgb_frame,
            )
        return None

    def get_rgb_frame(self) -> np.ndarray | None:
        return self._last_rgb

    def drive(self, linear_x_mps: float, angular_z_rps: float, duration_s: float) -> None:
        del linear_x_mps, angular_z_rps, duration_s

    def stop(self) -> None:
        pass

    def publish_alert(self, cluster: AnomalyCluster) -> dict[str, Any]:
        record = {
            "id": cluster.id,
            "name": f"ReconTwin {cluster.change_type}: {cluster.label}",
            "severity": cluster.severity,
            "category": "technical",
            "source_type": "replay",
            "centroid": list(cluster.centroid),
            "volume_m3": round(cluster.volume_m3, 4),
        }
        self.alerts.append(record)
        return record

    def upload_evidence(self, path: str | Path, cluster: AnomalyCluster) -> dict[str, Any]:
        record = {"cluster_id": cluster.id, "path": str(path)}
        self.uploads.append(record)
        return record

    def close(self) -> None:
        self._started = False

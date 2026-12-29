"""RobotAdapter protocol and pure-Python scan freshness/skew gate."""

from __future__ import annotations

from pathlib import Path
from typing import Protocol, runtime_checkable

import numpy as np

from recontwin.geometry import compute_cloud_hash, sanitize_points
from recontwin.models import AnomalyCluster, Pose3D, ScanPacket


@runtime_checkable
class RobotAdapter(Protocol):
    """Hardware- and runtime-agnostic robot sensor/motion interface."""

    def start(self) -> None: ...

    def get_pose(self) -> Pose3D | None: ...

    def wait_fresh_scan(self, timeout_s: float = 5.0) -> ScanPacket | None: ...

    def get_rgb_frame(self) -> np.ndarray | None: ...

    def drive(self, linear_x_mps: float, angular_z_rps: float, duration_s: float) -> None: ...

    def stop(self) -> None: ...

    def publish_alert(self, cluster: AnomalyCluster) -> dict | None: ...

    def upload_evidence(self, path: str | Path, cluster: AnomalyCluster) -> dict | None: ...

    def close(self) -> None: ...


class ScanFreshnessGate:
    """Reject duplicate, stale, empty, NaN-only, and pose-skewed point clouds."""

    def __init__(
        self,
        max_pose_skew_s: float = 0.25,
        max_scan_age_s: float = 1.5,
        min_range_m: float = 0.05,
        max_range_m: float = 30.0,
    ) -> None:
        self.max_pose_skew_s = float(max_pose_skew_s)
        self.max_scan_age_s = float(max_scan_age_s)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)

        self._last_hash: str | None = None
        self._last_seq: int = -1
        self._last_timestamp: float = float("-inf")

        self.accepted: int = 0
        self.stale_dropped: int = 0
        self.duplicate_dropped: int = 0
        self.pose_skew_dropped: int = 0
        self.empty_dropped: int = 0
        self.nan_dropped: int = 0

    def check(
        self,
        points: np.ndarray | None,
        timestamp: float,
        pose: Pose3D | None,
        seq: int | None = None,
        now_timestamp: float | None = None,
    ) -> tuple[np.ndarray | None, str]:
        """Validate a scan frame; returns (clean_xyz_or_None, reason)."""
        if pose is None:
            self.pose_skew_dropped += 1
            return None, "missing_pose"

        ts = float(timestamp)
        if now_timestamp is not None and (float(now_timestamp) - ts) > self.max_scan_age_s:
            self.stale_dropped += 1
            return None, "stale_age"

        if ts <= self._last_timestamp:
            self.stale_dropped += 1
            return None, "non_monotonic_timestamp"

        if seq is not None and seq <= self._last_seq:
            self.duplicate_dropped += 1
            return None, "non_monotonic_seq"

        skew = abs(ts - float(pose.timestamp))
        if skew > self.max_pose_skew_s:
            self.pose_skew_dropped += 1
            return None, f"pose_skew_{skew:.3f}s"

        clean, dropped = sanitize_points(
            points,
            min_range=self.min_range_m,
            max_range=self.max_range_m,
        )
        self.nan_dropped += dropped
        if clean.shape[0] == 0:
            self.empty_dropped += 1
            return None, "empty_or_invalid"

        digest = compute_cloud_hash(clean)
        if digest == self._last_hash:
            self.duplicate_dropped += 1
            return None, "duplicate_cloud"

        self._last_hash = digest
        self._last_timestamp = ts
        if seq is not None:
            self._last_seq = seq
        else:
            self._last_seq += 1
        self.accepted += 1
        return clean, "ok"

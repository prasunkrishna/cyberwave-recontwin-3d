"""Typed data models shared across mapping, change detection, adapters, and reports."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Literal

import numpy as np

ChangeType = Literal["added", "removed"]
SeverityLevel = Literal["info", "warning", "critical"]


@dataclass(slots=True)
class Pose3D:
    """Rigid 3D pose with quaternion in (x, y, z, w) order."""

    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    timestamp: float = 0.0
    frame_id: str = "world"

    def to_dict(self) -> dict[str, Any]:
        return {
            "position": list(self.position),
            "orientation_xyzw": list(self.orientation_xyzw),
            "timestamp": float(self.timestamp),
            "frame_id": self.frame_id,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Pose3D":
        pos = tuple(float(v) for v in data["position"])
        ori = tuple(float(v) for v in data.get("orientation_xyzw", (0.0, 0.0, 0.0, 1.0)))
        if len(pos) != 3 or len(ori) != 4:
            raise ValueError("Pose3D requires 3D position and 4D (x,y,z,w) quaternion")
        return cls(
            position=(pos[0], pos[1], pos[2]),
            orientation_xyzw=(ori[0], ori[1], ori[2], ori[3]),
            timestamp=float(data.get("timestamp", 0.0)),
            frame_id=str(data.get("frame_id", "world")),
        )


@dataclass(slots=True)
class ScanPacket:
    """Single sensor scan paired with robot pose and arrival metadata."""

    points_xyz: np.ndarray
    pose: Pose3D
    seq: int
    timestamp: float
    source: str = "replay"
    sensor_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sensor_offset_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    in_world_frame: bool = False
    rgb_frame: np.ndarray | None = None


@dataclass(slots=True)
class AnomalyCluster:
    """Clustered 3D volumetric difference between baseline and patrol scans."""

    id: str
    change_type: ChangeType
    centroid: tuple[float, float, float]
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]
    size_m: tuple[float, float, float]
    volume_m3: float
    point_count: int
    severity: SeverityLevel
    label: str
    evidence_image_path: str | None = None
    nearest_distance_m: float = 0.0
    mean_distance_m: float = 0.0
    confidence: float = 1.0
    vlm_caption: str | None = None

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["centroid"] = [round(v, 4) for v in self.centroid]
        data["bbox_min"] = [round(v, 4) for v in self.bbox_min]
        data["bbox_max"] = [round(v, 4) for v in self.bbox_max]
        data["size_m"] = [round(v, 4) for v in self.size_m]
        data["volume_m3"] = round(float(self.volume_m3), 4)
        data["nearest_distance_m"] = round(float(self.nearest_distance_m), 4)
        data["mean_distance_m"] = round(float(self.mean_distance_m), 4)
        data["confidence"] = round(float(self.confidence), 4)
        return data


@dataclass(slots=True)
class MissionMetrics:
    """Summary telemetry and quality metrics for a ReconTwin 3D inspection run."""

    raw_points: int
    voxel_points: int
    compression_ratio: float
    coverage_m2: float
    duration_s: float
    stale_dropped: int
    added_count: int
    removed_count: int
    duplicate_dropped: int = 0
    pose_skew_dropped: int = 0
    nan_dropped: int = 0
    occluded_count: int = 0
    baseline_voxels: int = 0
    patrol_voxels: int = 0
    voxel_size_m: float = 0.08
    change_threshold_m: float = 0.20
    robot_profile: str = "unitree/go2"
    runtime_mode: str = "replay"
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["compression_ratio"] = round(float(self.compression_ratio), 3)
        data["coverage_m2"] = round(float(self.coverage_m2), 3)
        data["duration_s"] = round(float(self.duration_s), 3)
        return data

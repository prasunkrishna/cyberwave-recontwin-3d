"""Vectorized NumPy 3D voxel-grid mapper with exact centroid accumulation."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from recontwin.geometry import (
    compose_se3,
    pose_to_se3,
    sanitize_points,
    transform_points,
    write_ply,
)
from recontwin.models import ScanPacket

_VOXEL_KEY_DTYPE = np.dtype([("x", np.int64), ("y", np.int64), ("z", np.int64)])


class VoxelMap3D:
    """Collision-free 3D voxel map computing exact running centroids per occupied voxel."""

    def __init__(
        self,
        voxel_size: float = 0.08,
        max_voxels: int = 500_000,
        min_range: float = 0.05,
        max_range: float = 30.0,
    ) -> None:
        if voxel_size <= 0:
            raise ValueError("voxel_size must be positive")
        if max_voxels <= 0:
            raise ValueError("max_voxels must be positive")
        self.voxel_size = float(voxel_size)
        self.max_voxels = int(max_voxels)
        self.min_range = float(min_range)
        self.max_range = float(max_range)

        self.raw_points: int = 0
        self.nan_or_range_dropped: int = 0
        self.scan_count: int = 0
        self.capped_dropped: int = 0

        self._keys: np.ndarray = np.empty((0, 3), dtype=np.int64)
        self._sums: np.ndarray = np.empty((0, 3), dtype=np.float64)
        self._counts: np.ndarray = np.empty((0,), dtype=np.int64)

    @property
    def voxel_count(self) -> int:
        return int(self._keys.shape[0])

    @property
    def compression_ratio(self) -> float:
        if self.voxel_count == 0:
            return 1.0
        return float(self.raw_points) / float(self.voxel_count)

    def _quantize_keys(self, points: np.ndarray) -> np.ndarray:
        return np.floor(points.astype(np.float64) / self.voxel_size).astype(np.int64)

    @staticmethod
    def _as_structured(keys: np.ndarray) -> np.ndarray:
        return np.ascontiguousarray(keys, dtype=np.int64).view(_VOXEL_KEY_DTYPE).reshape(-1)

    def add_points(self, points: np.ndarray | None, sanitize: bool = True) -> int:
        """Integrate world-frame (N, 3) points into the voxel map using exact centroids."""
        if points is None:
            return 0
        arr = np.asarray(points)
        if arr.size == 0:
            return 0

        if sanitize:
            # Skip range clipping here only when world points might be far from origin
            if arr.ndim != 2 or arr.shape[1] < 3:
                raise ValueError(f"Expected point cloud shape (N, >=3), got {arr.shape}")
            xyz = arr[:, :3].astype(np.float32)
            finite_mask = np.all(np.isfinite(xyz), axis=1)
            clean = np.ascontiguousarray(xyz[finite_mask], dtype=np.float32)
            dropped = int(xyz.shape[0] - clean.shape[0])
            self.nan_or_range_dropped += dropped
        else:
            clean = np.ascontiguousarray(arr[:, :3], dtype=np.float32)

        if clean.shape[0] == 0:
            return 0

        self.raw_points += int(clean.shape[0])
        new_keys = self._quantize_keys(clean)

        # Reduce incoming batch first for speed on dense scans
        new_struct = self._as_structured(new_keys)
        uniq_struct, inv = np.unique(new_struct, return_inverse=True)
        n_new = int(uniq_struct.shape[0])
        batch_sums = np.zeros((n_new, 3), dtype=np.float64)
        np.add.at(batch_sums, inv, clean.astype(np.float64))
        batch_counts = np.bincount(inv, minlength=n_new).astype(np.int64)
        batch_keys = uniq_struct.view(np.int64).reshape(n_new, 3)

        if self._keys.shape[0] == 0:
            merged_keys = batch_keys
            merged_sums = batch_sums
            merged_counts = batch_counts
        else:
            all_keys = np.vstack([self._keys, batch_keys])
            all_sums = np.vstack([self._sums, batch_sums])
            all_counts = np.concatenate([self._counts, batch_counts])
            all_struct = self._as_structured(all_keys)
            uniq_all, inv_all = np.unique(all_struct, return_inverse=True)
            m = int(uniq_all.shape[0])
            merged_sums = np.zeros((m, 3), dtype=np.float64)
            np.add.at(merged_sums, inv_all, all_sums)
            merged_counts = np.zeros((m,), dtype=np.int64)
            np.add.at(merged_counts, inv_all, all_counts)
            merged_keys = uniq_all.view(np.int64).reshape(m, 3)

        if merged_keys.shape[0] > self.max_voxels:
            self.capped_dropped += int(merged_keys.shape[0] - self.max_voxels)
            # Keep the voxels with the highest observation counts (tie-broken deterministically)
            keep_idx = np.argsort(-merged_counts, kind="stable")[: self.max_voxels]
            keep_idx = np.sort(keep_idx)
            merged_keys = merged_keys[keep_idx]
            merged_sums = merged_sums[keep_idx]
            merged_counts = merged_counts[keep_idx]

        self._keys = np.ascontiguousarray(merged_keys)
        self._sums = np.ascontiguousarray(merged_sums)
        self._counts = np.ascontiguousarray(merged_counts)
        return int(clean.shape[0])

    def add_scan(
        self,
        scan: ScanPacket,
        transform_to_world: bool = True,
        t_base_sensor: np.ndarray | None = None,
    ) -> int:
        """Sanitize a ScanPacket in sensor frame, transform to world frame, and integrate."""
        clean_sensor, dropped = sanitize_points(
            scan.points_xyz,
            min_range=self.min_range,
            max_range=self.max_range,
        )
        self.nan_or_range_dropped += dropped
        if clean_sensor.shape[0] == 0:
            return 0

        if transform_to_world and not scan.in_world_frame:
            t_world_base = pose_to_se3(scan.pose.position, scan.pose.orientation_xyzw)
            if t_base_sensor is None:
                t_bs = pose_to_se3(scan.sensor_offset_xyz, scan.sensor_offset_xyzw)
            else:
                t_bs = t_base_sensor
            t_world_sensor = compose_se3(t_world_base, t_bs)
            world_pts = transform_points(clean_sensor, t_world_sensor)
        else:
            world_pts = clean_sensor

        added = self.add_points(world_pts, sanitize=False)
        if added > 0:
            self.scan_count += 1
        return added

    def to_array(self) -> np.ndarray:
        """Return voxel centroids as a deterministic (M, 3) float32 array."""
        if self._keys.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float32)
        centroids = self._sums / self._counts[:, None]
        return np.ascontiguousarray(centroids, dtype=np.float32)

    def coverage_area_m2(self, cell_size: float | None = None) -> float:
        """Estimate horizontal 2D floorplan coverage in square meters."""
        pts = self.to_array()
        if pts.shape[0] == 0:
            return 0.0
        size = float(cell_size if cell_size is not None else self.voxel_size)
        if size <= 0:
            raise ValueError("cell_size must be positive")
        xy_keys = np.floor(pts[:, :2].astype(np.float64) / size).astype(np.int64)
        uniq_xy = np.unique(xy_keys, axis=0)
        return float(uniq_xy.shape[0]) * (size * size)

    def save_ply(
        self,
        path: str | Path,
        colors: np.ndarray | tuple[int, int, int] | None = None,
        binary: bool = False,
    ) -> Path:
        return write_ply(path, self.to_array(), colors=colors, binary=binary)

    def save_npz(self, path: str | Path, extra: dict[str, Any] | None = None) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        payload: dict[str, Any] = {
            "points": self.to_array(),
            "voxel_size": np.array([self.voxel_size], dtype=np.float32),
            "raw_points": np.array([self.raw_points], dtype=np.int64),
        }
        if extra:
            payload.update(extra)
        np.savez_compressed(out, **payload)
        return out

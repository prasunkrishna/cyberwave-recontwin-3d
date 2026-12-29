"""Volumetric 3D change detection using scipy cKDTree and 3D voxel BFS clustering."""

from __future__ import annotations

from collections import deque
from typing import Iterable

import numpy as np
from scipy.spatial import cKDTree

from recontwin.geometry import clip_floor
from recontwin.models import AnomalyCluster, ChangeType, SeverityLevel

# 26-connected neighbor offsets in 3D integer voxel space
_NEIGHBOR_OFFSETS: tuple[tuple[int, int, int], ...] = tuple(
    (dx, dy, dz)
    for dx in (-1, 0, 1)
    for dy in (-1, 0, 1)
    for dz in (-1, 0, 1)
    if not (dx == 0 and dy == 0 and dz == 0)
)

_SEVERITY_RANK: dict[SeverityLevel, int] = {"info": 0, "warning": 1, "critical": 2}


def _score_severity(change_type: ChangeType, size_m: tuple[float, float, float], volume_m3: float, point_count: int) -> SeverityLevel:
    dx, dy, dz = size_m
    if (
        volume_m3 >= 0.45
        or (change_type == "added" and max(dx, dy) >= 0.85 and dz >= 0.5)
        or point_count >= 120
    ):
        return "critical"
    if volume_m3 >= 0.08 or point_count >= 35:
        return "warning"
    return "info"


def _geometric_label(change_type: ChangeType, size_m: tuple[float, float, float], volume_m3: float) -> str:
    dx, dy, dz = size_m
    footprint = max(dx, dy)
    if change_type == "added":
        if dz >= 1.2 and footprint <= 0.7:
            return "added_tall_obstruction"
        if volume_m3 >= 0.35 and footprint >= 0.7:
            return "added_aisle_blockage"
        if volume_m3 >= 0.08:
            return "added_obstacle_box"
        return "added_debris_cluster"
    if footprint >= 0.8 and dz <= 0.45:
        return "removed_pallet"
    if volume_m3 >= 0.15:
        return "removed_object"
    return "removed_item_cluster"


def _ray_hits_aabb(
    origin: np.ndarray,
    targets: np.ndarray,
    bbox_min: tuple[float, float, float],
    bbox_max: tuple[float, float, float],
    pad_m: float,
) -> np.ndarray:
    """Vectorized 3D slab test: True when segment origin->target hits expanded AABB."""
    if targets.shape[0] == 0:
        return np.zeros((0,), dtype=bool)
    o = np.asarray(origin, dtype=np.float64)
    d = targets.astype(np.float64) - o[None, :]
    lo = np.asarray(bbox_min, dtype=np.float64) - float(pad_m)
    hi = np.asarray(bbox_max, dtype=np.float64) + float(pad_m)

    t_min = np.zeros((targets.shape[0],), dtype=np.float64)
    t_max = np.ones((targets.shape[0],), dtype=np.float64)
    valid = np.ones((targets.shape[0],), dtype=bool)

    for axis in range(3):
        da = d[:, axis]
        parallel = np.abs(da) < 1e-9
        valid &= ~(parallel & ((o[axis] < lo[axis]) | (o[axis] > hi[axis])))
        safe_da = np.where(parallel, 1.0, da)
        t1 = (lo[axis] - o[axis]) / safe_da
        t2 = (hi[axis] - o[axis]) / safe_da
        ta = np.minimum(t1, t2)
        tb = np.maximum(t1, t2)
        t_min = np.where(parallel, t_min, np.maximum(t_min, ta))
        t_max = np.where(parallel, t_max, np.minimum(t_max, tb))

    # Require strict interior intersection so co-planar surface points are not self-occluded
    return valid & (t_max >= t_min) & (t_min > 0.02) & (t_min < 0.98)


class ChangeDetector3D:
    """Detect added and removed 3D geometry between baseline and patrol voxel maps."""

    def __init__(
        self,
        threshold_m: float = 0.20,
        cluster_eps_m: float = 0.35,
        min_cluster_points: int = 12,
        min_z: float = 0.12,
        max_z: float | None = 4.0,
        occlusion_radius_m: float = 0.15,
    ) -> None:
        if threshold_m <= 0:
            raise ValueError("threshold_m must be positive")
        if cluster_eps_m <= 0:
            raise ValueError("cluster_eps_m must be positive")
        if min_cluster_points <= 0:
            raise ValueError("min_cluster_points must be positive")
        if occlusion_radius_m < 0:
            raise ValueError("occlusion_radius_m must be non-negative")
        self.threshold_m = float(threshold_m)
        self.cluster_eps_m = float(cluster_eps_m)
        self.min_cluster_points = int(min_cluster_points)
        self.min_z = float(min_z)
        self.max_z = float(max_z) if max_z is not None else None
        self.occlusion_radius_m = float(occlusion_radius_m)

        self.last_occluded_points: np.ndarray = np.empty((0, 3), dtype=np.float32)
        self.last_occluded_count: int = 0

    def _cluster_points(
        self,
        points: np.ndarray,
        distances: np.ndarray,
        change_type: ChangeType,
    ) -> list[AnomalyCluster]:
        if points.shape[0] < self.min_cluster_points:
            return []

        keys = np.floor(points.astype(np.float64) / self.cluster_eps_m).astype(np.int64)
        cell_to_indices: dict[tuple[int, int, int], list[int]] = {}
        for idx, row in enumerate(keys):
            cell = (int(row[0]), int(row[1]), int(row[2]))
            bucket = cell_to_indices.get(cell)
            if bucket is None:
                cell_to_indices[cell] = [idx]
            else:
                bucket.append(idx)

        visited: set[tuple[int, int, int]] = set()
        clusters: list[AnomalyCluster] = []

        # Deterministic traversal order across sorted voxel coordinates
        for seed in sorted(cell_to_indices.keys()):
            if seed in visited:
                continue
            queue: deque[tuple[int, int, int]] = deque([seed])
            visited.add(seed)
            member_indices: list[int] = []

            while queue:
                cx, cy, cz = queue.popleft()
                member_indices.extend(cell_to_indices[(cx, cy, cz)])
                for dx, dy, dz in _NEIGHBOR_OFFSETS:
                    nbr = (cx + dx, cy + dy, cz + dz)
                    if nbr in cell_to_indices and nbr not in visited:
                        visited.add(nbr)
                        queue.append(nbr)

            if len(member_indices) < self.min_cluster_points:
                continue

            c_pts = points[member_indices]
            c_dists = distances[member_indices]
            bmin = c_pts.min(axis=0)
            bmax = c_pts.max(axis=0)
            size = np.maximum(bmax - bmin, 0.0)
            # Enforce minimal non-zero thickness on planar clusters for volume calculation
            eff_size = np.maximum(size, 0.01)
            volume = float(eff_size[0] * eff_size[1] * eff_size[2])
            centroid = c_pts.mean(axis=0)
            size_tuple = (float(size[0]), float(size[1]), float(size[2]))
            count = int(c_pts.shape[0])
            mean_dist = float(c_dists.mean())
            nearest_dist = float(c_dists.min())
            severity = _score_severity(change_type, size_tuple, volume, count)
            label = _geometric_label(change_type, size_tuple, volume)
            confidence = float(np.clip(mean_dist / (self.threshold_m * 2.5), 0.5, 1.0))

            clusters.append(
                AnomalyCluster(
                    id="PENDING",
                    change_type=change_type,
                    centroid=(float(centroid[0]), float(centroid[1]), float(centroid[2])),
                    bbox_min=(float(bmin[0]), float(bmin[1]), float(bmin[2])),
                    bbox_max=(float(bmax[0]), float(bmax[1]), float(bmax[2])),
                    size_m=size_tuple,
                    volume_m3=volume,
                    point_count=count,
                    severity=severity,
                    label=label,
                    nearest_distance_m=nearest_dist,
                    mean_distance_m=mean_dist,
                    confidence=confidence,
                )
            )

        return clusters

    def _suppress_occluded_removed(
        self,
        sensor_origin: tuple[float, float, float],
        added_clusters: list[AnomalyCluster],
        removed_pts: np.ndarray,
        removed_d: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Exclude candidate removed points hidden in the shadow of an added cluster."""
        if not added_clusters or removed_pts.shape[0] == 0:
            return removed_pts, removed_d, np.empty((0, 3), dtype=np.float32)

        origin = np.asarray(sensor_origin, dtype=np.float64)
        occluded_mask = np.zeros((removed_pts.shape[0],), dtype=bool)
        for occluder in added_clusters:
            occluded_mask |= _ray_hits_aabb(
                origin,
                removed_pts,
                occluder.bbox_min,
                occluder.bbox_max,
                pad_m=self.occlusion_radius_m,
            )

        keep_mask = ~occluded_mask
        return (
            np.ascontiguousarray(removed_pts[keep_mask], dtype=np.float32),
            np.asarray(removed_d[keep_mask], dtype=np.float64),
            np.ascontiguousarray(removed_pts[occluded_mask], dtype=np.float32),
        )

    def detect(
        self,
        baseline_points: np.ndarray,
        patrol_points: np.ndarray,
        sensor_origin: tuple[float, float, float] | None = None,
    ) -> tuple[list[AnomalyCluster], np.ndarray, np.ndarray]:
        """Compare patrol against baseline and return (clusters, added_pts, removed_pts).

        When `sensor_origin` is provided (world XYZ of the patrol sensor), candidate
        `removed` points lying strictly in the ray-cast shadow behind any `added`
        cluster's expanded AABB are excluded and recorded in `self.last_occluded_points`
        and `self.last_occluded_count`.
        """
        self.last_occluded_points = np.empty((0, 3), dtype=np.float32)
        self.last_occluded_count = 0

        base = clip_floor(baseline_points, min_z=self.min_z, max_z=self.max_z)
        live = clip_floor(patrol_points, min_z=self.min_z, max_z=self.max_z)

        if base.shape[0] == 0 and live.shape[0] == 0:
            empty = np.empty((0, 3), dtype=np.float32)
            return [], empty, empty

        if base.shape[0] == 0:
            added_pts = live
            added_d = np.full((live.shape[0],), self.threshold_m * 2.0, dtype=np.float64)
            removed_pts = np.empty((0, 3), dtype=np.float32)
            removed_d = np.empty((0,), dtype=np.float64)
        elif live.shape[0] == 0:
            added_pts = np.empty((0, 3), dtype=np.float32)
            added_d = np.empty((0,), dtype=np.float64)
            removed_pts = base
            removed_d = np.full((base.shape[0],), self.threshold_m * 2.0, dtype=np.float64)
        else:
            base_tree = cKDTree(base.astype(np.float64))
            live_tree = cKDTree(live.astype(np.float64))

            d_live_to_base, _ = base_tree.query(live.astype(np.float64), k=1)
            d_base_to_live, _ = live_tree.query(base.astype(np.float64), k=1)

            added_mask = d_live_to_base > self.threshold_m
            removed_mask = d_base_to_live > self.threshold_m

            added_pts = np.ascontiguousarray(live[added_mask], dtype=np.float32)
            added_d = np.asarray(d_live_to_base[added_mask], dtype=np.float64)
            removed_pts = np.ascontiguousarray(base[removed_mask], dtype=np.float32)
            removed_d = np.asarray(d_base_to_live[removed_mask], dtype=np.float64)

        added_clusters = self._cluster_points(added_pts, added_d, "added")

        if sensor_origin is not None:
            removed_pts, removed_d, occluded_pts = self._suppress_occluded_removed(
                sensor_origin,
                added_clusters,
                removed_pts,
                removed_d,
            )
            self.last_occluded_points = occluded_pts
            self.last_occluded_count = int(occluded_pts.shape[0])

        clusters = added_clusters + self._cluster_points(removed_pts, removed_d, "removed")

        # Keep only clustered anomaly points for cleaner visualizations if desired
        clusters.sort(
            key=lambda c: (
                -_SEVERITY_RANK[c.severity],
                -c.volume_m3,
                -c.point_count,
                c.change_type,
                c.centroid,
            )
        )
        for idx, cluster in enumerate(clusters, start=1):
            cluster.id = f"ANOM-{idx:03d}"

        return clusters, added_pts, removed_pts


def summarize_anomalies(clusters: Iterable[AnomalyCluster]) -> tuple[int, int]:
    """Return (added_count, removed_count) from anomaly clusters."""
    added = 0
    removed = 0
    for c in clusters:
        if c.change_type == "added":
            added += 1
        else:
            removed += 1
    return added, removed

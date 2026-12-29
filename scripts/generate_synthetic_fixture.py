#!/usr/bin/env python3
"""Generate deterministic synthetic warehouse aisle point-cloud fixtures for ReconTwin 3D."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from recontwin.geometry import (
    GO2_LIDAR_OFFSET_XYZW,
    GO2_LIDAR_OFFSET_XYZ,
    compose_se3,
    pose_to_se3,
    transform_points,
    yaw_to_quat_xyzw,
)


def _sample_plane(
    rng: np.random.Generator,
    origin: tuple[float, float, float],
    u_vec: tuple[float, float, float],
    v_vec: tuple[float, float, float],
    n_points: int,
) -> np.ndarray:
    u = rng.random((n_points, 1))
    v = rng.random((n_points, 1))
    o = np.asarray(origin, dtype=np.float64)
    a = np.asarray(u_vec, dtype=np.float64)
    b = np.asarray(v_vec, dtype=np.float64)
    return (o + u * a + v * b).astype(np.float32)


def _sample_box(
    rng: np.random.Generator,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    n_points: int,
) -> np.ndarray:
    cx, cy, cz = center
    sx, sy, sz = size
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    per_face = max(1, n_points // 5)  # skip bottom face sitting on floor
    faces = [
        _sample_plane(rng, (cx - hx, cy - hy, cz - hz), (sx, 0, 0), (0, 0, sz), per_face),
        _sample_plane(rng, (cx - hx, cy + hy, cz - hz), (sx, 0, 0), (0, 0, sz), per_face),
        _sample_plane(rng, (cx - hx, cy - hy, cz - hz), (0, sy, 0), (0, 0, sz), per_face),
        _sample_plane(rng, (cx + hx, cy - hy, cz - hz), (0, sy, 0), (0, 0, sz), per_face),
        _sample_plane(rng, (cx - hx, cy - hy, cz + hz), (sx, 0, 0), (0, sy, 0), per_face),
    ]
    return np.vstack(faces)


def build_warehouse_world(
    rng: np.random.Generator,
    include_added_obstacle: bool,
    include_removed_pallet: bool,
) -> np.ndarray:
    """Build world-frame point cloud of a compact warehouse aisle bay."""
    parts: list[np.ndarray] = [
        # Floor (z = 0.0, clipped during diffing)
        _sample_plane(rng, (-1.0, -3.2, 0.0), (12.0, 0.0, 0.0), (0.0, 6.4, 0.0), 4500),
        # Side & end walls
        _sample_plane(rng, (-1.0, -3.2, 0.0), (12.0, 0.0, 0.0), (0.0, 0.0, 2.8), 3200),
        _sample_plane(rng, (-1.0, 3.2, 0.0), (12.0, 0.0, 0.0), (0.0, 0.0, 2.8), 3200),
        _sample_plane(rng, (-1.0, -3.2, 0.0), (0.0, 6.4, 0.0), (0.0, 0.0, 2.8), 1600),
        _sample_plane(rng, (11.0, -3.2, 0.0), (0.0, 6.4, 0.0), (0.0, 0.0, 2.8), 1600),
        # Storage racks on both sides
        _sample_box(rng, (3.2, -2.55, 0.90), (2.6, 0.9, 1.8), 1500),
        _sample_box(rng, (7.6, -2.55, 0.90), (2.6, 0.9, 1.8), 1500),
        _sample_box(rng, (2.2, 2.55, 0.90), (2.6, 0.9, 1.8), 1500),
        # Persistent Euro pallet stack (present in all runs)
        _sample_box(rng, (2.4, -1.55, 0.275), (1.2, 0.8, 0.55), 800),
    ]

    if include_removed_pallet:
        # Present in baseline and clean patrol; removed in obstacle patrol
        parts.append(_sample_box(rng, (7.2, 1.45, 0.30), (1.2, 0.8, 0.60), 900))

    if include_added_obstacle:
        # Dropped crate blocking the central aisle
        parts.append(_sample_box(rng, (4.8, 0.25, 0.425), (0.90, 0.80, 0.85), 1100))

    return np.vstack(parts).astype(np.float32)


def slice_into_sensor_scans(
    world_pts: np.ndarray,
    rng: np.random.Generator,
    scene_name: str,
    noise_std_m: float = 0.015,
    pose_drift_m: float = 0.0,
    yaw_drift_deg: float = 0.0,
    inject_nans: bool = True,
    max_sensor_range_m: float = 6.2,
) -> dict[str, np.ndarray]:
    """Slice a warehouse cloud into Go2 patrol scans transformed into sensor frame."""
    waypoints = [
        (0.5, 0.0, 0.45, 0.0),
        (2.0, 0.05, 0.45, 0.04),
        (3.6, -0.04, 0.45, -0.03),
        (5.2, 0.03, 0.45, 0.02),
        (6.8, -0.02, 0.45, -0.02),
        (8.4, 0.0, 0.45, 0.0),
    ]

    t_base_sensor = pose_to_se3(GO2_LIDAR_OFFSET_XYZ, GO2_LIDAR_OFFSET_XYZW)

    poses_pos: list[list[float]] = []
    poses_ori: list[list[float]] = []
    poses_ts: list[float] = []
    scan_ts: list[float] = []
    scan_seqs: list[int] = []
    payload: dict[str, np.ndarray] = {}

    for i, (wx, wy, wz, wyaw) in enumerate(waypoints):
        dx = float(rng.normal(0.0, pose_drift_m)) if pose_drift_m > 0 else 0.0
        dy = float(rng.normal(0.0, pose_drift_m)) if pose_drift_m > 0 else 0.0
        dyaw = float(np.deg2rad(rng.normal(0.0, yaw_drift_deg))) if yaw_drift_deg > 0 else 0.0

        true_pos = (wx, wy, wz)
        true_ori = yaw_to_quat_xyzw(wyaw)
        reported_pos = (wx + dx, wy + dy, wz)
        reported_ori = yaw_to_quat_xyzw(wyaw + dyaw)

        t_world_base_true = pose_to_se3(true_pos, true_ori)
        t_world_sensor_true = compose_se3(t_world_base_true, t_base_sensor)
        t_sensor_world = np.linalg.inv(t_world_sensor_true)

        sensor_pts = transform_points(world_pts, t_sensor_world)
        dists = np.linalg.norm(sensor_pts.astype(np.float64), axis=1)
        keep = (dists >= 0.12) & (dists <= max_sensor_range_m)
        local = sensor_pts[keep]
        if noise_std_m > 0 and local.shape[0] > 0:
            local = local + rng.normal(0.0, noise_std_m, size=local.shape).astype(np.float32)

        if inject_nans and i == 1:
            bad = np.array(
                [[np.nan, 1.0, 0.2], [np.inf, 0.0, 0.5], [0.01, 0.0, 0.0]],
                dtype=np.float32,
            )
            local = np.vstack([local, bad])

        t_now = 100.0 + i * 0.5
        payload[f"scan_{i}"] = np.ascontiguousarray(local, dtype=np.float32)
        poses_pos.append(list(reported_pos))
        poses_ori.append(list(reported_ori))
        poses_ts.append(t_now)
        scan_ts.append(t_now + 0.04)  # realistic 40 ms sensor latency (<= 0.25 s limit)
        scan_seqs.append(i + 1)

    payload["scan_count"] = np.array([len(waypoints)], dtype=np.int64)
    payload["in_world_frame"] = np.array([False], dtype=np.bool_)
    payload["sensor_offset_xyz"] = np.asarray(GO2_LIDAR_OFFSET_XYZ, dtype=np.float32)
    payload["poses_position"] = np.asarray(poses_pos, dtype=np.float32)
    payload["poses_orientation_xyzw"] = np.asarray(poses_ori, dtype=np.float32)
    payload["poses_timestamp"] = np.asarray(poses_ts, dtype=np.float64)
    payload["scan_timestamps"] = np.asarray(scan_ts, dtype=np.float64)
    payload["scan_seqs"] = np.asarray(scan_seqs, dtype=np.int64)
    payload["scene_name"] = np.array([scene_name])
    return payload


def generate_all(out_dir: Path = Path("fixtures/synthetic")) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)

    base_world = build_warehouse_world(
        rng=np.random.default_rng(101),
        include_added_obstacle=False,
        include_removed_pallet=True,
    )
    obstacle_world = build_warehouse_world(
        rng=np.random.default_rng(202),
        include_added_obstacle=True,
        include_removed_pallet=False,
    )
    clean_noisy_world = build_warehouse_world(
        rng=np.random.default_rng(303),
        include_added_obstacle=False,
        include_removed_pallet=True,
    )

    np.savez_compressed(
        out_dir / "baseline.npz",
        **slice_into_sensor_scans(
            base_world,
            rng=np.random.default_rng(11),
            scene_name="warehouse_aisle_baseline",
            noise_std_m=0.012,
        ),
    )
    np.savez_compressed(
        out_dir / "patrol_with_obstacle.npz",
        **slice_into_sensor_scans(
            obstacle_world,
            rng=np.random.default_rng(22),
            scene_name="warehouse_aisle_patrol_obstacle",
            noise_std_m=0.015,
            pose_drift_m=0.01,
            yaw_drift_deg=0.3,
        ),
    )
    np.savez_compressed(
        out_dir / "patrol_noisy_clean.npz",
        **slice_into_sensor_scans(
            clean_noisy_world,
            rng=np.random.default_rng(33),
            scene_name="warehouse_aisle_patrol_noisy_clean",
            noise_std_m=0.025,
            pose_drift_m=0.02,
            yaw_drift_deg=0.5,
        ),
    )

    ground_truth = {
        "added": [
            {
                "name": "aisle_crate",
                "centroid": [4.8, 0.25, 0.425],
                "size_m": [0.90, 0.80, 0.85],
            }
        ],
        "removed": [
            {
                "name": "euro_pallet_stack_b",
                "centroid": [7.2, 1.45, 0.30],
                "size_m": [1.20, 0.80, 0.60],
            }
        ],
    }
    (out_dir / "ground_truth.json").write_text(json.dumps(ground_truth, indent=2), encoding="utf-8")
    print(f"Generated synthetic fixtures in {out_dir.resolve()}")


if __name__ == "__main__":
    generate_all()

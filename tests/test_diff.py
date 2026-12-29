import json
from pathlib import Path

import numpy as np

from recontwin.adapters.replay import ReplayAdapter
from recontwin.diff import ChangeDetector3D
from recontwin.mapper import VoxelMap3D

FIXTURE_DIR = Path("fixtures/synthetic")


def _load_voxel_map(path: Path) -> np.ndarray:
    adapter = ReplayAdapter(path)
    adapter.start()
    vmap = VoxelMap3D(voxel_size=0.08)
    while (scan := adapter.wait_fresh_scan()) is not None:
        vmap.add_scan(scan)
    return vmap.to_array()


def test_zero_false_positives_under_noise_and_pose_drift() -> None:
    base = _load_voxel_map(FIXTURE_DIR / "baseline.npz")
    noisy_clean = _load_voxel_map(FIXTURE_DIR / "patrol_noisy_clean.npz")

    detector = ChangeDetector3D(
        threshold_m=0.20,
        cluster_eps_m=0.35,
        min_cluster_points=12,
        min_z=0.12,
    )
    clusters, _, _ = detector.detect(base, noisy_clean)
    assert len(clusters) == 0, f"Unexpected false positives: {[c.to_dict() for c in clusters]}"


def test_detects_added_obstacle_and_removed_pallet_accurately() -> None:
    base = _load_voxel_map(FIXTURE_DIR / "baseline.npz")
    patrol = _load_voxel_map(FIXTURE_DIR / "patrol_with_obstacle.npz")
    gt = json.loads((FIXTURE_DIR / "ground_truth.json").read_text(encoding="utf-8"))

    detector = ChangeDetector3D(
        threshold_m=0.20,
        cluster_eps_m=0.35,
        min_cluster_points=12,
        min_z=0.12,
    )
    clusters, added_pts, removed_pts = detector.detect(base, patrol)
    added = [c for c in clusters if c.change_type == "added"]
    removed = [c for c in clusters if c.change_type == "removed"]

    assert len(added) == 1
    assert len(removed) == 1
    assert added_pts.shape[0] > 0
    assert removed_pts.shape[0] > 0

    gt_added = np.asarray(gt["added"][0]["centroid"], dtype=np.float64)
    gt_removed = np.asarray(gt["removed"][0]["centroid"], dtype=np.float64)

    # Check horizontal (XY) centroid error <= 0.10 m and 3D centroid error <= 0.15 m
    # (floor clipping at z>=0.12 slightly shifts Z centroid upward vs full box center)
    assert np.linalg.norm(np.asarray(added[0].centroid[:2]) - gt_added[:2]) <= 0.10
    assert np.linalg.norm(np.asarray(added[0].centroid) - gt_added) <= 0.15
    assert np.linalg.norm(np.asarray(removed[0].centroid[:2]) - gt_removed[:2]) <= 0.10
    assert np.linalg.norm(np.asarray(removed[0].centroid) - gt_removed) <= 0.15


def test_phase2_live_occlusion_shadow_suppression() -> None:
    """Verify real Go2 MuJoCo fixtures suppress rear shadow removals while keeping real ones."""
    b_raw = np.load("fixtures/phase2_live_baseline.npz")["points_concat"]
    p_raw = np.load("fixtures/phase2_live_patrol.npz")["points_concat"]

    # Verified Phase 2 Go2 world-frame pose height (z=0.40 m from PoseHandle v0)
    z_off = np.array([0.0, 0.0, 0.40], dtype=np.float32)
    bm = VoxelMap3D(voxel_size=0.08)
    bm.add_points(b_raw + z_off)
    pm = VoxelMap3D(voxel_size=0.08)
    pm.add_points(p_raw + z_off)
    base_pts = bm.to_array()
    patrol_pts = pm.to_array()

    detector = ChangeDetector3D(
        threshold_m=0.20,
        cluster_eps_m=0.35,
        min_cluster_points=12,
        min_z=0.12,
        occlusion_radius_m=0.15,
    )

    # Without sensor_origin: rear shadow behind upright pallet produces ANOM-002 & ANOM-003
    raw_clusters, _, _ = detector.detect(base_pts, patrol_pts)
    assert len([c for c in raw_clusters if c.change_type == "added"]) == 1
    assert len([c for c in raw_clusters if c.change_type == "removed"]) == 2
    assert detector.last_occluded_count == 0

    # With Go2 sensor_origin: both shadow removals are suppressed, leaving only ANOM-001
    clean_clusters, _, _ = detector.detect(
        base_pts,
        patrol_pts,
        sensor_origin=(0.0, 0.0, 0.40),
    )
    assert len(clean_clusters) == 1
    assert clean_clusters[0].change_type == "added"
    assert clean_clusters[0].point_count == 407
    assert detector.last_occluded_count == 40
    # Ground truth upright Euro pallet at (1.60, 0.00): 6.2 cm 2D error
    err_xy = float(np.linalg.norm(np.asarray(clean_clusters[0].centroid[:2]) - np.array([1.60, 0.00])))
    assert err_xy <= 0.07

    # Unoccluded removed pallet placed clearly to the right of the barricade MUST still be detected
    rng = np.random.default_rng(7)
    unoccluded_pallet = rng.uniform(
        low=[1.8, -2.2, 0.25],
        high=[2.6, -1.6, 0.65],
        size=(80, 3),
    ).astype(np.float32)
    base_with_unocc = np.vstack([base_pts, unoccluded_pallet])
    mixed_clusters, _, _ = detector.detect(
        base_with_unocc,
        patrol_pts,
        sensor_origin=(0.0, 0.0, 0.40),
    )
    added_m = [c for c in mixed_clusters if c.change_type == "added"]
    removed_m = [c for c in mixed_clusters if c.change_type == "removed"]
    assert len(added_m) == 1
    assert len(removed_m) == 1
    assert removed_m[0].centroid[1] < -1.5
    assert detector.last_occluded_count == 40

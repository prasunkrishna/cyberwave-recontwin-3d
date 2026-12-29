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

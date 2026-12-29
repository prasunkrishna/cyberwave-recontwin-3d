# ReconTwin 3D

Autonomous 3D voxel mapping and volumetric change-detection digital twin built on **Cyberwave** for the **Cyberwave Builders Program (Cohort 3, Simulation Track)**.

> **Status:** Phase 0 live `unitree/go2` MuJoCo probe complete + Phase 1 headless core, synthetic fixtures, `pytest` suite, static PNG & standalone interactive HTML 3D mission report complete. Ready for Phase 2 live MuJoCo baseline/patrol run.

## Architecture

- **Headless Core (`src/recontwin/`, pure `numpy` + `scipy` + `pillow` — zero `open3d` required):**
  - `geometry.py`: SE(3) pose math (`T_world_base @ T_base_sensor`), point sanitization (NaN/Inf/range stripping), floor clipping, BLAKE2b cloud hashing, and pure-Python ASCII/binary `.ply` I/O.
  - `mapper.py`: `VoxelMap3D` collision-free vectorized integer voxel hashing with exact running centroids and memory cap.
  - `diff.py`: `ChangeDetector3D` using `scipy.spatial.cKDTree` nearest-neighbor differencing + O(N) 26-connected 3D voxel BFS clustering with severity scoring and geometric labels.
  - `classifier.py`: deterministic geometric labels + Pillow HUD evidence frame annotator + opt-in VLM hook.
  - `report.py`: standalone, zero-CDN interactive HTML5 3D canvas mission report (`report.html`) + headless `matplotlib` Top-Down/Elevation PNG (`overview.png`).
- **Adapters (`src/recontwin/adapters/`):**
  - `base.py`: `RobotAdapter` protocol + `ScanFreshnessGate` (rejects duplicate, stale, non-monotonic, missing-pose, and pose-skewed `>0.25 s` clouds).
  - `replay.py`: offline `.npz` multi-scan replay adapter (0 credits).
  - `cyberwave_adapter.py`: production `cyberwave==0.7.8` adapter implementing all verified Phase 0 SDK guards (`twin.locomotion.move` with signed `angular_z`, `twin.lidar.on_pointcloud`, `PoseView` `v0`→`v1` method/nested extraction, `supported_simulation_backends` check, `preflight()` dict check, `duration` cap, and `try/finally` stop).
- **Optional Local Viewer (`src/recontwin/viewer.py`):** lazy-imported `open3d` interactive desktop window via `--live-viewer` (laptop `[viewer]` extra only).

## Quickstart (Offline, 0 Credits)

```bash
python3 -m pip install -e '.[dev]'
python3 scripts/generate_synthetic_fixture.py
pytest -v
recontwin demo-offline --out outputs/demo_offline
```

Optional desktop live Open3D viewer (Windows/macOS/Linux with GUI):

```bash
python3 -m pip install -e '.[viewer]'
recontwin demo-offline --out outputs/demo_offline --live-viewer
```

## Phase 1 Synthetic Benchmark (`unitree/go2` Replay)

| Metric | Value |
| :--- | :--- |
| Raw Points (baseline + patrol) | `180,980` |
| Voxel Map Points (`0.08 m` voxels) | `63,324` (`2.86×` compression) |
| Horizontal Coverage | `52.3 m²` |
| False Positives (`patrol_noisy_clean.npz`, σ=2.5 cm + pose jitter) | `0` |
| Added Crate (`ANOM-001`) XY Centroid Error | `<= 0.10 m` (detected `critical` `added_aisle_blockage`) |
| Removed Pallet (`ANOM-002`) XY Centroid Error | `<= 0.10 m` (detected `critical` `removed_object`) |
| NaN / Inf / Out-of-Range Returns Stripped | `6` |
| Offline Pipeline Runtime | `~1.0 s` |

## Hardware Profiles

- **Primary:** `unitree/go2` (`lidar_4d`, 360°×90°, `radar` offset `z=-0.15 m`, `front_camera` 1280×720)
- **Swap Proof:** `waveshare/ugv-beast` (`lidar_2d`, `front_camera` 640×480)

See [docs/PLAN.md](docs/PLAN.md) and [docs/PHASE0_FINDINGS.md](docs/PHASE0_FINDINGS.md) for the full technical plan and verified Phase 0 probe report.

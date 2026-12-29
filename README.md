# ReconTwin 3D

Autonomous 3D voxel mapping and volumetric change-detection digital twin built on **Cyberwave** (`cyberwave==0.7.8`) for the **Cyberwave Builders Program (Cohort 3, Simulation Track)**.

![ReconTwin 3D live MuJoCo Go2 change-detection overview](docs/phase2_live_overview.png)

> **Real MuJoCo validation complete:** An upright `cyberwave/epal` barricade placed at `(1.60, 0.00) m` in front of a `unitree/go2` was localized from **407 live `lidar_4d` points** at `(1.562, 0.049) m` (**6.2 cm 2D error**, **17.1x voxel compression**), ray-cast occlusion suppression eliminated **40/46 rear shadow voxels** (`ANOM-002` and `ANOM-003` false removals reduced to **0**), and a live alert fired in Cyberwave (`cw.publish_alert`).

## Architecture

```mermaid
flowchart LR
    subgraph Sensors["Cyberwave Twin (unitree/go2 or waveshare/ugv-beast)"]
        L["lidar_4d / lidar_2d\non_pointcloud (~10 Hz)"]
        C["front_camera\n1280x720 RGB"]
        P["pose.get('v0')\nSE(3) feedback"]
    end

    subgraph Gate["Adapter & Freshness Gate"]
        AD["CyberwaveAdapter / ReplayAdapter"]
        SG["ScanFreshnessGate\nNaN, range, dup hash, skew <= 0.25 s"]
    end

    subgraph Core["Pure Headless 3D Core (NumPy + SciPy)"]
        VM["VoxelMap3D\n0.08 m running centroids"]
        CD["ChangeDetector3D\ncKDTree + 26-conn BFS"]
        OC["Ray-AABB Occlusion Filter\nsuppresses rear LiDAR shadows"]
    end

    subgraph Out["Cyberwave & Operator Outputs"]
        AL["publish_alert + 2-step\nattachments upload"]
        RP["overview.png + standalone\nreport.html (zero CDN)"]
        VW["Optional local Open3D\n--live-viewer"]
    end

    L --> AD
    C --> AD
    P --> AD
    AD --> SG --> VM --> CD --> OC
    OC --> AL
    OC --> RP
    OC --> VW
```

## Verified Live MuJoCo Benchmark (`unitree/go2`)

| Metric | Live Phase 2 Result | Synthetic Phase 1 Benchmark |
| :--- | :--- | :--- |
| Runtime Backend | Cyberwave Cloud MuJoCo (~0.015 credits) | Offline Replay (0 credits) |
| Raw Points (baseline + patrol) | `12,454` | `180,980` |
| Voxel Map Points (`0.08 m` voxels) | `728` (**17.1x compression**) | `63,324` (`2.86x` compression) |
| Added Obstacle (`ANOM-001`) | `407` real `lidar_4d` pts, `0.733 m3` (`CRITICAL`) | `758` pts, `0.752 m3` (`CRITICAL`) |
| 2D Centroid Error | **6.2 cm** (`3.8 cm` X, `4.9 cm` Y) | `<= 10.0 cm` (added & removed) |
| Rear Occlusion False Alarms | **0** (40/46 shadow pts suppressed via ray-AABB) | N/A (unoccluded viewpoint) |
| Noisy Clean Patrol False Positives | N/A | **0** (`sigma=2.5 cm` + pose jitter) |
| Live Cyberwave Alert | Fired (`source_type="simulation"`) | Logged via `ReplayAdapter` |

## Why Headless NumPy + SciPy?

- Core mapping, diffing, clustering, ray-cast occlusion suppression, `.ply` I/O, and the interactive HTML5 3D viewer (`report.html`) have **zero `open3d` dependency** (~55 MB install on Linux CI / Cloud VMs, zero `libGL` issues).
- `open3d` is strictly an optional `[viewer]` extra for the local desktop window (`--live-viewer`).

## Quickstart (Offline, 0 Credits)

```bash
python3 -m pip install -e '.[dev]'
python3 scripts/generate_synthetic_fixture.py
pytest -v
recontwin demo-offline --out outputs/demo_offline
```

To diff two `.ply` maps with ray-cast occlusion-shadow suppression enabled:

```bash
recontwin diff \
  --baseline outputs/baseline.ply \
  --patrol outputs/patrol.ply \
  --sensor-origin 0.0,0.0,0.40 \
  --out outputs/diff_clean
```

Optional local desktop Open3D viewer:

```bash
python3 -m pip install -e '.[viewer]'
recontwin demo-offline --out outputs/demo_offline --live-viewer
```

## Live Cyberwave MuJoCo Run (Local Machine with MQTT)

1. Copy `.env.example` to `.env` and fill `CYBERWAVE_API_KEY`, `CYBERWAVE_ENVIRONMENT_ID`, and `CYBERWAVE_TWIN_UUID`.
2. Verify all environment props declare `mujoco` in `supported_simulation_backends` (note: `unitree/go2` and `cyberwave/epal` are MuJoCo-ready; `cyberwave/generic-box` is `playground`-only).
3. Run a short capped probe or scan:

```bash
recontwin probe --robot unitree/go2 --mode simulation --max-duration 180
recontwin scan --robot unitree/go2 --mode simulation --max-duration 240 --capture-seconds 20 --out outputs/live_scan.ply
```

All simulations call `cw.environments.simulations.preflight(..., backend="mujoco")`, enforce server-side `duration` caps, and stop active runs in `try/finally`.

## Hardware Swap (`unitree/go2` -> `waveshare/ugv-beast`)

`CyberwaveAdapter` isolates asset differences inside `ROBOT_PROFILES` (`src/recontwin/adapters/cyberwave_adapter.py`):

| Profile | LiDAR Sensor | Camera | Offset XYZ | Max Speed |
| :--- | :--- | :--- | :--- | :--- |
| `unitree/go2` (default) | `lidar_4d` (360x90 deg) | `front_camera` (1280x720) | `(0.0, 0.0, -0.15)` | `0.60 m/s` |
| `waveshare/ugv-beast` | `lidar_2d` | `front_camera` (640x480) | `(0.0, 0.0, 0.10)` | `0.35 m/s` |

Switch robots or runtime backends with flags:

```bash
recontwin scan --robot waveshare/ugv-beast --mode simulation --max-duration 240
recontwin scan --robot unitree/go2 --mode live --max-duration 240
```

## Real `cyberwave==0.7.8` SDK Traps Caught & Documented

1. `cw.on_pointcloud(...)` fired **0** events on Go2 MuJoCo; `twin.lidar.on_pointcloud(...)` (`cyberwave.twin.sensors.lidar.LidarSensorHandle`) delivered 130+ live `(47..53, 3)` `float32` clouds at ~10 Hz.
2. `move` is absent from Go2's MQTT catalog; `drive()` dispatches `move_forward` / `move_backward` / `turn_left` / `turn_right` with clamped speeds.
3. `cw.attachments.upload` requires a 2-step flow (`attachments.create(...)`, then `attachments.upload(att.uuid, file_path, filename=...)`).
4. `SimulationManager.preflight()` returns a `dict`, and `cw.affect()` returns `Cyberwave`, so cleanup calls `SimulationManager.stop(env_id, sim_id)`.
5. `PoseHandle.get(version="v0")` returned live world pose while `v1` returned `None`; `frame_id()`, `translation_dict()`, and `orientation_dict()` are methods.
6. `cyberwave/generic-box` supports only `['playground']` and causes HTTP 400 on MuJoCo startup; use `cyberwave/epal` instead.

See [docs/PLAN.md](docs/PLAN.md), [docs/PHASE0_FINDINGS.md](docs/PHASE0_FINDINGS.md), [docs/PHASE2_RESULTS.md](docs/PHASE2_RESULTS.md), [docs/DEMO_SCRIPT.md](docs/DEMO_SCRIPT.md), and [docs/SOCIAL_DRAFTS.md](docs/SOCIAL_DRAFTS.md).

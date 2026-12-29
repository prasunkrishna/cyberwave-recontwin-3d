# Master Implementation Plan (v2, Final Stress-Tested): ReconTwin 3D

## Goal Description

Build and submit a standout, internship-worthy entry for the **Cyberwave Builders Program, Cohort 3 (Simulation Track)** safely ahead of the extended deadline: **Friday, January 8, 2027 at 11:59 PM IST (6:29 PM UTC)**. Target submission: **Wednesday, January 6, 2027** (48-hour buffer; Typeform allows **one submission only with no edits**).

### Verified Environment & Readiness (Current State)
* **GitHub Repo (both Local & Remote connected):** `https://github.com/prasunkrishna/cyberwave-recontwin-3d` (`main`, starter commit `27153b9` pushed with `.gitignore`, `AGENTS.md`, `README.md`, `bridge.py`, `laptop_watcher.py`, `SETUP.md`).
* **Local Laptop:** Python `3.12.3`, `cyberwave==0.7.8`, `numpy==1.26.4`, `open3d==0.19.0`, `cv2==4.9.0`, `git` + Windows Credential Manager, `CYBERWAVE_API_KEY` verified live against `PRASUN's Workspace` (`9074e00b-f000-43e7-87ac-f57ba9b44802`), RelayDesk `local` verified live on channel `okmTIjxqOnBpXOghVA8z`.
* **Cloud Remote Agent:** `BRIDGE_KEY` Network Secret + `BRIDGE_URL` + `BRIDGE_ROLE=remote` saved, GitHub plugin linked (`prasunkrishna`), Remote Project created for `prasunkrishna/cyberwave-recontwin-3d`, RelayDesk Shared Note (`ReconTwin 3D Setup & Verified SDK`) live on `okmTIjxqOnBpXOghVA8z`.
* **Original college work untouched:** `C:\Users\kaush\Desktop\ROS\indoor\controllers\drone_mapping\drone_mapping.py` is read-only reference only.
* **Zero `src/` code written and zero Cyberwave credits spent so far.**

### Why ReconTwin 3D Wins Against Observed Cohort 3 Competition
Public environments visible in Cyberwave already cover *ShelfSentry SO-101*, *NAGRIK (Multi-Agent Substation Inspection)*, *warehouse inspection with Go2 + drone*, *Sentinel Patrol Robot With Memory*, *Pothole Patrol*, *CycloneSwarm*, and *Smog Sheriff*. Almost every project is a generic patrol + RGB camera + VLM alert demo.

**ReconTwin 3D** upgrades your 6th-semester Webots NumPy + Open3D voxel mapper into an **autonomous 3D volumetric reconstruction and digital-twin change-detection agent** on Cyberwave's **`unitree/go2`** (built-in 4D LiDAR + 1280x720 RGB):
1. Patrols a Cyberwave MuJoCo facility and builds a voxel-downsampled 3D baseline map (cyan).
2. Runs a second patrol after a scene change (dropped crate, blocked aisle, moved pallet).
3. Performs **3D nearest-neighbor volumetric differencing + floor removal + 3D connected-component clustering** to isolate added and removed geometry (red / yellow bounding boxes with dimensions, centroid, volume, point count).
4. Captures the matching RGB frame at each anomaly, runs deterministic geometry + OpenCV labeling (with optional pluggable VLM), fires a Cyberwave `publish_alert(..., source_type="simulation")`, uploads evidence via `cw.attachments`, and renders both an **interactive standalone HTML 3D mission report** and an optional **live Open3D desktop viewer** for the demo video.

---

## User Review Required

> [!IMPORTANT]
> **This v2 plan incorporates a full source-code audit of `cyberwave==0.7.8` and Antigravity Remote Agents Linux VMs.** It caught **4 additional silent bugs** beyond v1 (stale point-cloud fallback, `turn_right` positive `angular_z`, missing controller policy error, and the **400.8 MB** `open3d` Linux wheel on headless Cloud VMs).

> [!WARNING]
> **Credit & Laptop Discipline:**
> * MuJoCo costs **~0.6 credits/hour** (€50 starter credit).
> * **All core algorithms, synthetic benchmarks, unit tests, and HTML report generation run offline on the Cloud Remote Agent (0 credits, 0 laptop load).**
> * Live MuJoCo runs happen **only on your laptop** (because Antigravity Network Secrets inject into HTTP only, not MQTT sockets!), strictly capped with `duration=600` (or `duration=180` in Phase 0) and `try/finally: sim.stop()`.

---

## Open Questions

Default choices are **(Recommended)** so we can start right after you approve:

1. **Demo Scene:** **(Recommended) Compact warehouse/facility aisle** (built from Cyberwave primitives + `cyberwave/epal` + `cyberwave/generic-box`) for fast MuJoCo startup, crisp point clouds, and clean before/after obstacle injection, OR `cyberwave/electric-substation`?
2. **Classifier:** **(Recommended) Tiered** (always-on deterministic 3D geometry + OpenCV evidence crop; optional VLM flag only if an API key is provided so demos never fail on rate limits)?
3. **Phase 0 Probe:** Approve **one** short (~3 to 5 min, ~0.05 credit) MuJoCo simulation run on your laptop right after approval to capture real `unitree/go2` `lidar_4d` + pose + `front_camera` samples before the Cloud Agent writes the live Cyberwave adapter?

---

## Architecture & Remote VM Setup

```mermaid
flowchart LR
    subgraph CloudVM["Cloud Remote Agent (Linux VM, 0 credits)"]
        ENV[".agents/environment.json\nnumpy + scipy + pillow + pytest (~55 MB)"]
        CORE["src/recontwin/\ngeometry, mapper, diff, classifier, report, replay, cli"]
        TEST["tests/ (pytest suite + synthetic 3D fixtures)"]
        OUT1["outputs/demo_offline/\nbaseline.ply, patrol.ply, metrics.json, report.html"]
    end

    subgraph Sync["GitHub + RelayDesk (okmTIjxqOnBpXOghVA8z)"]
        GH["prasunkrishna/cyberwave-recontwin-3d"]
        RD["1 handoff per milestone\n(zero ping-pong loops)"]
    end

    subgraph Laptop["Local Windows Laptop (only when needed)"]
        P0["Phase 0: 3-min MuJoCo probe\nunitree/go2 lidar_4d + pose + RGB"]
        SIM["Phase 2+: Live MuJoCo baseline & patrol\nCYBERWAVE_API_KEY + MQTT"]
        O3D["Optional Open3D live viewer\n(open3d 0.19.0 already installed)"]
        VID["1080p Demo Video (<2:45)\nDiscord + X/Reddit + Typeform"]
    end

    P0 -->|sample .npz fixture| GH
    GH --> ENV --> CORE --> TEST --> OUT1
    CORE --> GH
    GH --> RD --> Laptop
    GH --> SIM --> O3D --> VID
```

### Remote Agent System Setup (Planned, Automated!)
Because each fresh Antigravity Remote chat starts in a clean Linux VM, committing **`.agents/environment.json`** automatically installs the lightweight headless stack on startup (NO `open3d` 400.8 MB wheel, NO `libGL` system package crashes, NO secrets!):

```json
{
  "install": "python3 -m pip install --no-input -e '.[dev]'"
}
```

Where `pyproject.toml` splits dependencies cleanly:
* **Core (`dependencies`, ~55 MB Linux total):** `numpy>=1.26.0`, `scipy>=1.11.0`, `pillow>=10.0.0`, `cyberwave>=0.7.8` (no heavy ML/Torch/Open3D required!).
* **`dev` extra (Cloud VM & CI):** `pytest>=8.0.0`, `matplotlib>=3.8.0` (only ~10 MB for static top-down/isometric PNGs).
* **`viewer` extra (Local Laptop ONLY, already installed):** `open3d>=0.18.0` (`open3d 0.19.0` already exists on your Windows laptop!).

> [!NOTE]
> **Why `scipy.spatial.cKDTree` + vectorized voxel hashing + 3D voxel connected components instead of hard-requiring `open3d` in core?**
> Verified PyPI Linux x86_64 wheel sizes: `open3d 0.20.0` is **400.8 MB** (plus risk of missing `libGL.so.1` in headless containers), whereas `scipy 1.18.1` is **35.3 MB** and pure-Python `.ply` writing takes ~25 lines. Core mapping, downsampling, nearest-neighbor diffing, and clustering stay **fast, deterministic, and 100% identical** on both Linux Cloud VM and Windows Laptop. Open3D powers **only** the optional `--live-viewer` interactive window on your laptop!

---

## Complete Stress-Test Matrix: 14 Failure Modes Caught & Fixed Up Front

| # | Bug / Risk | Verified Evidence (Source / Doc) | Prevention Built Into Code |
| :--- | :--- | :--- | :--- |
| 1 | Wrong robot chosen (no 3D sensor) | `cw.assets` probe: `dji/tello` & `dji/mini-3` are RGB-only; `mir/mir-250` is 2D laser only (no RGB) | Primary twin = `unitree/go2` (`lidar_4d` 360x90°, 21,600 pts/s + 1280x720 `front_camera`); backup swap = `waveshare/ugv-beast` (`lidar_2d` + OAK-D-Lite `depth_camera` + `front_camera`) |
| 2 | `move_forward(1.0)` treats distance as speed | `twin/capabilities/locomotion.py`: arg 1 is **m/s**, `DEFAULT_BURST_DURATION_S = 1.0`, `DEFAULT_BURST_RATE_HZ = 20.0` | Wrap in `MotionController.drive(linear_x_mps, angular_z_rps, duration_s)` with velocity clamps and `stop()` in `finally` |
| 3 | `turn_right(angle)` sign quirk | `twin/capabilities/locomotion.py`: both `turn_left` and `turn_right` send `angular_z = +abs(angle)` | Always call `twin.locomote.move(linear_x=..., angular_z=signed_val, duration=...)` directly instead of `turn_right()` |
| 4 | `Cannot send motion commands without an attached teleop controller policy.` | Cyberwave troubleshooting docs | Set `CYBERWAVE_SDK_AUTO_ATTACH_CONTROLLER=1` in local run instructions and verify Go2 controller policy during Phase 0 |
| 5 | Stale point cloud stamped at new robot pose (ghost walls + fake red alerts!) | `twin/sensors/pointcloud.py`: `get_pointcloud()` *"Falls back to the last known value if nothing fresher arrives in time"* | Use `on_pointcloud` callback with monotonic arrival timestamp + sequence hash; reject duplicate/stale clouds or pose skew `> 0.25 s` |
| 6 | Corrupt / empty / local-frame XYZ cloud | `pointcloud.py`: strips RGB, returns `N×3` float32 XYZ in sensor frame, warns if `point_stride` omitted, can return `None` | Sanitize (`np.isfinite`, range `0.05..30.0 m`) + transform via `T_world_base @ T_base_radar` (Go2 `radar` offset `z=-0.15 m`) |
| 7 | Zero/missing pose before feedback | `twin/capabilities/pose.py`: `PoseHandle.get(version="v1")` reads `/pose` (`pose_xyzw`) and returns `None` before feedback (never fabricated zero) | Block scan integration until `pose.position is not None and pose.orientation is not None`; verify whether MuJoCo publishes `v0` (`/position`+`/rotation`) or `v1` (`/pose`) in Phase 0 |
| 8 | `SimulationNotRunningError` / orphan billed MuJoCo run | `simulation_support.py` + `troubleshooting.md`: `playground` has no sensors; `affect("simulation")` needs env/twin first | Resolve `environment_id` + twin **before** `cw.affect()`; call `simulations.preflight()`; enforce `duration` cap + `try/finally: sim.stop()` |
| 9 | MuJoCo lag from 21,600 pts/s raycasting | `simulation-timing.md` | Set Studio Advanced Settings **Range sensor rate** to 2 to 5 Hz; keep **Range self-hit fallback** OFF |
| 10 | False anomaly alerts from floor or pose noise | Standard LiDAR SLAM noise at voxel boundaries | Clip floor (`z >= 0.12 m`), require KD-tree distance `> change_threshold_m` (default `0.20 m`), filter clusters `< min_points` (default `12`) |
| 11 | `open3d` crashes or stalls Cloud Remote VM | Verified PyPI wheel size `400.8 MB` + headless GL risk | Core engine uses `numpy` + `scipy` (~35 MB, pure-Python `.ply` writer) + self-contained HTML 3D viewer; `open3d` stays optional (`--live-viewer` on laptop only) |
| 12 | MQTT fails on Cloud VM with Network Secrets | Antigravity Network Secrets proxy injects HTTP headers only, not raw MQTT sockets | Cloud VM runs `replay` + pure Python + unit tests + docs; Laptop runs live MQTT/MuJoCo simulations |
| 13 | Unnecessary Cloud ↔ Laptop ping-pong loops | Agent coordination risk | `AGENTS.md` enforces max 1 `handoff` per milestone, 1 `ack --status done`, zero confirmation loops, max 2 retries before reporting `error` |
| 14 | One-shot Typeform mistake or missed deadline | Typeform allows 1 submission, zero edits; Discord `#show-your-build` mandatory | Finish by **Wed Jan 6, 2027** (48h buffer); incognito link verification gate before submitting |

---

## Proposed File Changes (Not Created Yet)

All changes live in `C:\Users\kaush\Downloads\Cyberwave` (`prasunkrishna/cyberwave-recontwin-3d`).

### Environment & Packaging

#### [NEW] `.agents/environment.json`
Automatic lightweight setup script for every fresh Cloud Remote Agent container (`python3 -m pip install --no-input -e '.[dev]'`). Zero secrets.

#### [NEW] `pyproject.toml`
Package `recontwin` with core deps (`numpy`, `scipy`, `pillow`, `cyberwave`), `dev` extra (`pytest`, `matplotlib`), `viewer` extra (`open3d`), and CLI entry point `recontwin = recontwin.cli:main`.

#### [NEW] `.env.example`
Template for `CYBERWAVE_API_KEY`, `CYBERWAVE_ENVIRONMENT_ID`, `CYBERWAVE_TWIN_UUID`, `CYBERWAVE_SDK_AUTO_ATTACH_CONTROLLER=1`, and optional `OPENAI_API_KEY` / `GEMINI_API_KEY`.

---

### Core 3D Engine (Headless, Pure `numpy` + `scipy`, Zero Cyberwave Dependency)

#### [NEW] `src/recontwin/__init__.py`
Version and top-level exports.

#### [NEW] `src/recontwin/models.py`
Dataclasses: `Pose3D` (position `(x, y, z)` + quaternion `(x, y, z, w)` + `timestamp`), `ScanPacket` (`points_xyz`, `pose`, `seq`, `timestamp`, `source`), `AnomalyCluster` (id, change_type `added|removed`, centroid, bbox_min, bbox_max, size_m, volume_m3, point_count, severity, label, evidence_image_path), `MissionMetrics` (raw_points, voxel_points, compression_ratio, coverage_m2, duration_s, stale_dropped, added_count, removed_count).

#### [NEW] `src/recontwin/geometry.py`
* Pure NumPy `quat_xyzw_to_matrix`, `pose_to_se3`, `transform_points` (handles `T_world_sensor = T_world_base @ T_base_sensor`).
* `sanitize_points(points, min_range=0.05, max_range=30.0)` stripping NaN/Inf and self-hit/out-of-range returns.
* `clip_floor(points, min_z=0.12)` and `write_ply(path, points, colors=None)` / `read_ply(path)` (pure Python/NumPy ASCII or binary `.ply`, zero Open3D needed!).

#### [NEW] `src/recontwin/mapper.py`
Direct upgrade of your Webots `drone_mapping.py`:
* `VoxelMap3D(voxel_size=0.08)` using vectorized integer voxel-key hashing (`np.floor(pts / voxel_size).astype(np.int64)`) to compute exact voxel centroids with deterministic deduplication and memory cap (`max_voxels`).
* `add_scan()`, `to_array()`, `save_ply()` / `save_npz()`, `coverage_area_m2()` (2D occupied cell projection).

#### [NEW] `src/recontwin/diff.py`
`ChangeDetector3D(threshold_m=0.20, cluster_eps_m=0.35, min_cluster_points=12, min_z=0.12)`:
* Builds `scipy.spatial.cKDTree` on baseline & patrol voxel maps.
* Extracts `added_points` (live points `> threshold_m` from baseline) and `removed_points` (baseline points `> threshold_m` from live).
* Groups anomaly points using fast 3D voxel-grid BFS/union-find connected components (zero `scikit-learn`/`open3d` dependency, `O(N)` speed!) into sorted `AnomalyCluster` records with severity scoring (`info` / `warning` / `critical` by volume + height).

#### [NEW] `src/recontwin/classifier.py`
Deterministic geometric + OpenCV crop annotator (draws box/stats banner onto captured RGB image) with optional pluggable VLM labeler (`--vlm`, graceful timeout fallback).

#### [NEW] `src/recontwin/report.py`
* Generates standalone **`outputs/report.html`** with an embedded interactive 3D point-cloud canvas (orbit/zoom, cyan baseline, red added anomalies, yellow removed voxels, bounding boxes, mission metrics card, base64 RGB evidence thumbnails, zero external CDN needed if inline canvas JS!).
* Generates static **`outputs/overview.png`** (top-down + side elevation view via `matplotlib` `Agg` headless backend) for GitHub README and Discord/X posts.

---

### Runtime Adapters, Viewer & CLI

#### [NEW] `src/recontwin/adapters/base.py`
`RobotAdapter` protocol: `start()`, `get_pose()`, `wait_fresh_scan()`, `get_rgb_frame()`, `drive()`, `stop()`, `publish_alert()`, `upload_evidence()`, `close()`.

#### [NEW] `src/recontwin/adapters/replay.py`
Offline `.npz` replay adapter (loads synthetic or Phase-0 recorded scans + RGB frames, 0 credits).

#### [NEW] `src/recontwin/adapters/cyberwave_adapter.py`
Production `cyberwave==0.7.8` adapter implementing ALL 14 stress-test guards:
* Config profiles for `unitree/go2` (default) and `waveshare/ugv-beast` (hardware-swap proof).
* Resolves env & twin before `cw.affect()`, runs `preflight()`, checks controller policy, caps `duration`, stops sim in `try/finally`.
* `on_pointcloud` freshness gate (drops stale/duplicate frames, checks pose timestamp skew `<= 0.25 s`).
* Signed `twin.locomote.move(linear_x=..., angular_z=..., duration=...)`.
* `twin.get_frame(format="numpy", source="cloud")`, `cw.publish_alert(...)`, safe attachment upload.

#### [NEW] `src/recontwin/viewer.py`
Optional laptop-only live interactive Open3D window (`try: import open3d` lazily inside function only when `--live-viewer` is passed).

#### [NEW] `src/recontwin/cli.py`
Commands: `recontwin demo-offline`, `recontwin probe`, `recontwin scan`, `recontwin diff`.

---

### Synthetic Fixtures & Automated Tests

#### [NEW] `scripts/generate_synthetic_fixture.py`
Builds deterministic warehouse aisle scans (`baseline.npz`, `patrol_with_obstacle.npz`, `patrol_noisy_clean.npz`) with walls, shelves, Euro pallets, realistic sensor noise, slight pose drift, dropped aisle crate, and removed pallet.

#### [NEW] `tests/test_geometry.py`, `tests/test_mapper.py`, `tests/test_diff.py`, `tests/test_cli_replay.py`
Verify SE(3) transforms, NaN/Inf stripping, `.ply` round-trip, voxel compression ratio, **zero false positives under Gaussian noise + pose jitter**, centroid accuracy `<= 0.10 m`, removed-object detection, stale-scan rejection, and full `demo-offline` CLI artifacts.

---

## Phased Execution Schedule (Target Submit: Jan 6, 2027)

| Date | Phase | Where It Runs | Deliverable |
| :--- | :--- | :--- | :--- |
| **Wed Dec 30** | **Phase 0: Sensor Probe** | **Local Laptop** (~3 to 5 min MuJoCo, ~0.05 credits) | Confirm live `unitree/go2` `lidar_4d` payload, `pose` version (`v0` vs `v1`), controller policy, and `front_camera` RGB; save 1 tiny sample `.npz` + push to GitHub + 1 RelayDesk handoff to `remote`. |
| **Wed Dec 30 to Thu Dec 31** | **Phase 1: Core Build & CI Tests** | **Cloud Remote Agent** (0 credits, 0 laptop load) | Create `.agents/environment.json`, `pyproject.toml`, full `src/recontwin/` (excluding live MQTT tuning), synthetic fixtures, `report.html`, and passing `pytest` suite; push + 1 RelayDesk handoff to `local`. |
| **Fri Jan 1** | **Phase 2: Live MuJoCo Demo Run** | **Local Laptop** | Set up compact warehouse bay in Cyberwave Studio (Range sensor rate 2 to 5 Hz, self-hit OFF), record Baseline scan, drop 1 obstacle box, run Patrol scan, verify red anomaly box + Cyberwave Alert + evidence attachment. |
| **Sat Jan 2** | **Phase 3: Polish & Swap Proof** | **Cloud + Local** (1 handoff) | Tune thresholds from real MuJoCo noise, optional VLM flag, config swap test (`waveshare/ugv-beast`), finalize README + architecture diagram + quantitative results table. |
| **Sun Jan 3** | **Phase 4: WIP Discord Post** | **Local** | Push final clean public repo; post short WIP screenshot/clip in `#show-your-build` (Cohort tag). |
| **Mon Jan 4** | **Phase 5: Demo Video (<2:45)** | **Local Laptop** | Record 1080p split-screen: Cyberwave MuJoCo patrol + live Open3D cyan/red 3D diff map + RGB evidence + Cyberwave Alert firing + 1-line `cw.affect("live")` swap. |
| **Tue Jan 5** | **Phase 6: Social Launch & Final Discord Post** | **Local** | Native 25s clip on **X** (tag `@cyberwave_com`, repo link in reply) + **Reddit** (`r/robotics`, honest engineering writeup) around 6:30 to 8:30 PM IST; post final `#show-your-build` message and copy exact URL. |
| **Wed Jan 6** | **Phase 7: Verify & Submit** | **Local** | Incognito-verify all 4 links; submit Typeform (`https://form.typeform.com/to/NPF0C6NL`) **once**, 48 hours early. |
| **Thu Jan 7 to Fri Jan 8** | **Safety Buffer** | Contingency only | Strictly reserved for unexpected blockers before **Fri Jan 8, 2027 at 11:59 PM IST**. |

---

## Verification Plan

### Automated Tests (Cloud VM & Laptop, 0 Credits)
```bash
pytest -v
recontwin demo-offline --out outputs/demo_offline
```
**Pass criteria:**
* 100% `pytest` green (zero false positives on noisy clean patrol; injected obstacle centroid error `<= 0.10 m`; stale/duplicate scan rejected; NaN/Inf stripped).
* `outputs/demo_offline/` contains `baseline.ply`, `patrol.ply`, `anomalies.json`, `metrics.json`, `overview.png`, and standalone `report.html`.

### Manual Verification (Laptop Only)
1. **Phase 0 Probe:** Run short `duration=180` MuJoCo check on `unitree/go2`; confirm `(N, 3)` finite XYZ point cloud, live pose stream (`v0`/`v1`), valid RGB frame, and clean `sim.stop()` confirmation (`status: stopped`).
2. **Phase 2 End-to-End:** Empty aisle Baseline -> drop 1 `cyberwave/generic-box` -> Patrol -> verify 1 red anomaly cluster at box coordinates, 1 active alert in Cyberwave **Alerts** tab, and uploaded RGB crop.
3. **Final Incognito Check:** Public GitHub repo loads logged out, video `< 3:00`, `#show-your-build` post has Cohort tag, X/Reddit post link is public.

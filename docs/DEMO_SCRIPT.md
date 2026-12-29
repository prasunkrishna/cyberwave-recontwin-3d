# ReconTwin 3D: Demo Video Script (2:30 Target, Hard Cap < 2:45)

Recording specs: 1080p, 30 fps, crisp mic voiceover, clean terminal font (16 pt+).
Layout: Split-screen when showing live MuJoCo + 3D diff map (`open3d` desktop viewer or standalone `report.html`).

---

## 0:00 to 0:18 | Hook (Problem + Visual Payoff)
- **Visual:** Show `docs/phase2_live_overview.png` or live Open3D rotating point cloud: cyan baseline, red upright Euro pallet `ANOM-001` at `(1.56, 0.05) m`, purple suppressed rear shadows.
- **Voiceover:** "Most warehouse patrol demos only check 2D camera frames. ReconTwin 3D gives a Unitree Go2 inside Cyberwave MuJoCo full 3D volumetric memory: it maps an aisle once, patrols again, detects dropped or removed geometry to 6.2 centimeter accuracy, suppresses LiDAR shadow false alarms, and raises real Cyberwave alerts."

## 0:18 to 0:42 | Live MuJoCo Baseline & Obstacle Injection
- **Visual:** Cyberwave Studio showing `ReconTwin 3D Dev Bay` with `unitree/go2` and flat Euro pallets (`cyberwave/epal`). Cut to terminal running baseline capture, then show upright `epal` barricade dropped at `(1.60, 0.00) m`.
- **Voiceover:** "On the baseline pass, the Go2 streams live `lidar_4d` clouds at 10 Hz through `twin.lidar.on_pointcloud`. Every frame goes through a freshness gate that strips NaNs, hashes duplicates, and rejects stale or pose-skewed scans. Next, we place an upright Euro pallet directly in the aisle."

## 0:42 to 1:15 | Real 3D Change Detection + Occlusion Suppression (Hero Moment)
- **Visual:** Side-by-side before/after of `ChangeDetector3D`:
  1. First pass without ray-cast filtering: red `ANOM-001` plus two yellow rear shadows (`ANOM-002`, `ANOM-003`).
  2. Toggle `sensor_origin=(0.0, 0.0, 0.40)`: 40 of 46 shadow voxels flip to soft purple (`Occluded`), leaving **only** `ANOM-001` (`407` real LiDAR points, `0.733 m3`, **6.2 cm 2D error**, **17.1x voxel compression**).
- **Voiceover:** "A naive 3D diff flags the missing pallet behind the barricade as two fake 'removed' alerts. Adding a vectorized 3D ray-AABB occlusion filter from the Go2's sensor origin automatically suppresses 40 of those 46 shadow voxels, cutting false removals to zero while still catching unoccluded removed pallets."

## 1:15 to 1:42 | Interactive HTML Report & Cyberwave Alert
- **Visual:** Orbit `outputs/demo_offline/report.html` (zero-CDN HTML5 canvas), click `ANOM-001` to zoom in, toggle `Occluded`, show annotated evidence PNG, then switch tab to Cyberwave **Alerts** showing the live `simulation` alert fired on `unitree/go2`.
- **Voiceover:** "The core engine runs headless in pure NumPy and SciPy with zero Open3D dependency in CI. It generates a standalone zero-CDN 3D HTML report, annotated RGB evidence, and pushes a live alert straight into Cyberwave."

## 1:42 to 2:05 | Hardware Swap & Runtime Portability
- **Visual:** Terminal showing `ROBOT_PROFILES` (`unitree/go2` vs `waveshare/ugv-beast`) and the 1-flag switch (`--robot waveshare/ugv-beast --mode simulation` and `--mode live`). Show `pytest -v` passing all tests offline for 0 credits.
- **Voiceover:** "Everything sits behind a clean `RobotAdapter` interface. Swapping from a Go2 4D LiDAR to a Waveshare UGV Beast or switching `simulation` to `live` is one flag, and all unit tests replay recorded fixtures offline for zero MuJoCo credits."

## 2:05 to 2:30 | Engineering Takeaways & Closing
- **Visual:** Quick scroll through `docs/PHASE2_RESULTS.md` SDK traps table + GitHub repo URL `github.com/prasunkrishna/cyberwave-recontwin-3d`.
- **Voiceover:** "Building this live on `cyberwave 0.7.8` caught six real SDK quirks from MQTT command catalogs to `generic-box` MuJoCo compatibility and 2-step attachment uploads, all documented and guarded in the repo. Code, fixtures, tests, and the interactive report are open-source on GitHub."

---

## Pre-Record Checklist
- Close unrelated browser tabs and mute OS notifications.
- Re-verify `Active sim after stop: None` after recording so zero credits linger.
- Confirm final clip duration is under **2:45** before uploading.

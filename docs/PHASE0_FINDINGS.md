# Phase 0 Live MuJoCo Probe Findings (`unitree/go2`)

Date: 2026-12-29 UTC (2026-12-30 IST)
Environment: `ReconTwin 3D Dev Bay` (`eab44ecc-cef5-4c59-89de-312627a6b117`)
Go2 Twin: `c0fe4478-4fee-41b0-a1d2-34eff261f44a` (`LocomoteJointCameraTwin`)
MuJoCo Run: `c966833e-50bc-4146-86f4-ae8e3126f2ae` (stopped cleanly; `active_after_stop: None`)

## Verified Results

1. **Preflight:** `backend="mujoco"`, `eligible=True`, `available_backends=["mujoco", "mujoco_warp", "isaac"]`, zero blocking assets once non-MuJoCo props were removed.
2. **MuJoCo Prop Compatibility Trap:**
   - `unitree/go2`: `['playground', 'mujoco', 'isaac']` (OK)
   - `cyberwave/epal` (Euro pallet): `['playground', 'mujoco']` (OK)
   - `cyberwave/generic-box`: `['playground']` ONLY -> causes HTTP 400 (`Mujoco simulation is not enabled`). Do NOT use `generic-box` in MuJoCo unless explicitly enabled first.
3. **LiDAR Streaming (`lidar_4d`):**
   - `cw.on_pointcloud(...)` and `cw.on_lidar(...)`: **0 events**.
   - **`LidarSensorHandle(go2, "lidar_4d").on_pointcloud(cb)` / `go2.lidar.on_pointcloud(cb)`**: **130 real events** in ~13 seconds (~10 Hz!), shape `(47..53, 3)` `float32`, **100% finite** in the sparse open-void test with 2 flat pallets.
   - Direct `get_pointcloud(timeout=8.0)`: returned `(48, 3)` `float32`, 48 finite points.
4. **RGB Camera (`front_camera`):**
   - `go2.list_camera_sensor_ids()` -> `['front_camera']`.
   - `go2.get_frame(format="bytes", source="cloud", sensor_id="front_camera")` -> crisp 6,941-byte JPEG rendering both Euro pallets clearly (`fixtures/phase0_front_camera.jpg`).
5. **Twin Class API Fix:**
   - Exact class is `LocomoteJointCameraTwin`.
   - Use **`go2.locomotion`** (NOT `go2.locomote`), **`go2.navigation`**, **`go2.lidar`**, **`go2.camera`**, **`go2.pose`**, **`go2.get_pose()`**, **`go2.alerts`**.
6. **Pose Feedback Observation:**
   - `PoseView.frame_id()`, `.translation_dict()`, and `.orientation_dict()` are **methods** (`()`), NOT attributes.
   - During the idle 6-second window (before motion ran), `position` and `orientation` were `None`. In Phase 2, test `go2.pose.get()`, `go2.get_pose()`, and `go2.navigation` during actual motion so we handle live pose + fallback odometry cleanly.
7. **Notice on Credit Safety:**
   - Server-capped `duration=240` + `try/finally: sim.stop()` worked cleanly (`Active sim after stop: None`). Total runtime was ~71 seconds (~0.01 credits).

## Phase 1 Assignment for Cloud Remote Agent

Read `AGENTS.md` and `docs/PLAN.md` completely, then implement **Phase 1** on branch `main` (or a PR branch merged cleanly if preferred; direct `main` is fine for this solo hackathon repo):

1. `.agents/environment.json` (`{"install": "python3 -m pip install --no-input -e '.[dev]'"}`, NO secrets, NO `open3d`!).
2. `pyproject.toml` (core: `numpy`, `scipy`, `pillow`, `cyberwave`; `dev`: `pytest`, `matplotlib`; `viewer`: `open3d` laptop-only!).
3. `.env.example` (template only, no real values).
4. Pure headless core under `src/recontwin/`:
   - `__init__.py`, `models.py`, `geometry.py`, `mapper.py`, `diff.py`, `classifier.py`, `report.py`, `cli.py`, `viewer.py` (lazy `open3d` import only inside `--live-viewer`).
   - `adapters/base.py`, `adapters/replay.py`, `adapters/cyberwave_adapter.py` (using **verified** `twin.locomotion`, `twin.lidar.on_pointcloud`, `supported_simulation_backends` guard, `preflight()`, `try/finally: sim.stop()`, signed `move()`, stale-frame rejection, `PoseView` method calls).
5. `scripts/generate_synthetic_fixture.py` (compact warehouse aisle with walls, racks, Euro pallets, noise, slight pose drift, injected obstacle, removed pallet; generates `baseline.npz`, `patrol_with_obstacle.npz`, `patrol_noisy_clean.npz`).
6. `tests/test_geometry.py`, `tests/test_mapper.py`, `tests/test_diff.py`, `tests/test_cli_replay.py` (all passing under `pytest -v`).
7. Run `recontwin demo-offline --out outputs/demo_offline` to verify `baseline.ply`, `patrol.ply`, `anomalies.json`, `metrics.json`, `overview.png`, and standalone interactive `report.html` (do NOT commit `outputs/`).
8. Push to GitHub, update Shared Note if needed, and send **ONE** RelayDesk `handoff` message to `local` on channel `okmTIjxqOnBpXOghVA8z` with exact commit SHA + verification output.

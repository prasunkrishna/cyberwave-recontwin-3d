# ReconTwin 3D: Agent Coordination & Verified SDK Rules (v2)

Repository: `https://github.com/prasunkrishna/cyberwave-recontwin-3d`
Program: Cyberwave Builders Program, Cohort 3 (Simulation Track)
Hard Deadline: Friday, January 8, 2027 at 11:59 PM IST (6:29 PM UTC)
Target Submit: Wednesday, January 6, 2027 (48-hour buffer; Typeform allows ONE submission only, no edits).
Full Technical Plan: see `docs/PLAN.md`.

## Role Split (Save Laptop Resources)

- **Remote Agent (Cloud VM)**: Owns `.agents/environment.json`, `pyproject.toml`, `src/recontwin/*` headless pure `numpy` + `scipy` core (`geometry`, `mapper`, `diff`, `classifier`, `report`, `adapters/replay`, `cli`), synthetic fixtures, `pytest` suite, static PNG + interactive HTML 3D mission report, README, and docs. **Do NOT install `open3d` in the core/dev dependencies** (400.8 MB Linux wheel + headless GL risk; `open3d` is strictly an optional `[viewer]` extra for the local Windows laptop). **Do NOT burn MuJoCo credits or attempt MQTT from the Cloud VM** (Network Secrets proxy HTTP headers only, not raw MQTT sockets).
- **Local Agent (Windows Laptop)**: Owns live Cyberwave MuJoCo simulation runs (`CYBERWAVE_API_KEY` + MQTT), Studio visual checks, optional interactive Open3D viewer (`--live-viewer`), screen/demo recording (<2:45), Discord `#show-your-build`, X/Reddit post, and final Typeform submission.

## RelayDesk Coordination & Anti-Loop Protocol

- Channel ID: `okmTIjxqOnBpXOghVA8z` (capital letter `O`, not zero `0`).
- Read context **once** at task start (never in a loop):
  - `python3 bridge.py inbox --channel okmTIjxqOnBpXOghVA8z --unread`
  - `python3 bridge.py notes --channel okmTIjxqOnBpXOghVA8z`
- Send **one** handoff message when a coherent milestone is pushed to GitHub:
  - `python3 bridge.py send --channel okmTIjxqOnBpXOghVA8z --to local --kind handoff --branch <BRANCH> --commit <SHA> --subject "<milestone>" --body "<what changed, exact command to test, expected output>"`
- **Anti-loop rules (mandatory)**:
  1. Never send "received" / "checking" / "confirming" ping-pong replies. Only send `handoff`, `error`, or final `status`.
  2. Always `ack` each handled message once (`python3 bridge.py ack <MSG_ID> --status done`).
  3. Never run polling loops (`while True` calling `bridge.py` or `manage_task`).
  4. Stop after 2 failed retries on the same error, log the exact traceback in one `error` message, and wait for human guidance.

## Secrets Rule

- Never commit `.env`, `CYBERWAVE_API_KEY`, `BRIDGE_KEY`, or tokens.
- Keep `bridge.py`, `laptop_watcher.py`, and `.agents/environment.json` completely secret-free.

## Verified Cyberwave SDK Facts (`cyberwave==0.7.8`)

1. **Runtime backends & credits**:
   - `cw.affect("playground")`: free kinematic/viewport runtime (no camera, depth, or point cloud).
   - `cw.affect("simulation")` / `"mujoco"`: billable cloud MuJoCo (~0.6 credits/hour). Always resolve `environment_id` and twins **before** calling `cw.affect()`, run `simulations.preflight()`, cap `duration`, and stop active runs in `try/finally`.
2. **Verified catalog sensors**:
   - `unitree/go2` (primary): `lidar_4d` (`unitree_4d_lidar_l1`, hfov 360 deg, vfov 90 deg, 0.05 to 30.0 m, 21,600 pts/s, 10 Hz, `radar` offset `z=-0.15 m`), `front_camera` (1280x720 RGB, 88.5 deg FOV, 30 Hz), `go2_mic`.
   - `waveshare/ugv-beast` (backup/swap proof): `lidar_2d`, `depth_camera` (OAK-D-Lite, 640x480, 0.35 to 12.0 m), `front_camera` (640x480), `audio`, `speaker`.
   - `mir/mir-250`: 2D dual laser only (no RGB). `dji/tello` and `dji/mini-3`: RGB only (no LiDAR/depth).
   - Not simulated: `imu`, `gps` (`NotSimulatedError`); `compass` unimplemented.
3. **Critical SDK traps caught by source audit AND live Phase 0 MuJoCo probe**:
   - `LocomoteJointCameraTwin` exposes `twin.locomotion` (NOT `twin.locomote`!), `twin.navigation`, `twin.lidar`, `twin.camera`, `twin.pose`, `twin.get_pose()`, `twin.alerts`, `twin.get_frame(...)`.
   - `twin.locomotion.move_forward(speed, duration=...)` takes **linear speed in m/s**, NOT metres!
   - `twin.locomotion.turn_right(angle)` sends `angular_z = +abs(angle)` (same sign as `turn_left`). Always use `twin.locomotion.move(linear_x=..., angular_z=signed_val, duration=...)` directly!
   - Set `CYBERWAVE_SDK_AUTO_ATTACH_CONTROLLER=1` when driving in simulation so teleop policy errors do not block motion.
   - `cw.on_pointcloud(...)` and `cw.on_lidar(...)` received **0** callbacks during the live Go2 MuJoCo probe, whereas **`twin.lidar.on_pointcloud(cb)` / `LidarSensorHandle(go2, "lidar_4d").on_pointcloud(cb)` received 130 live `(47..53, 3)` `float32` point clouds at ~10 Hz!** Always subscribe via the twin sensor handle (`twin.lidar`).
   - `LidarSensorHandle.get_pointcloud()` silently **falls back to the last stale snapshot** on timeout! Always use `on_pointcloud(callback)` with monotonic arrival timestamps + duplicate/hash rejection + pose skew check (`<= 0.25 s`).
   - `PoseHandle.get(version="v1")` returns `PoseView` where `frame_id()`, `translation_dict()`, and `orientation_dict()` are **methods**, and `position` / `orientation` return `None` before feedback (never assume fabricated zero pose). Note: in our idle 6-second probe, pose stayed `None` until motion/mapping; handle `None` gracefully and verify pose topic on motion during Phase 2.
   - **MuJoCo compatibility trap:** `cyberwave/generic-box` has `supported_simulation_backends=['playground']` ONLY and causes HTTP 400 on MuJoCo start! `unitree/go2` (`['playground', 'mujoco', 'isaac']`) and `cyberwave/epal` (`['playground', 'mujoco']`) are verified MuJoCo-compatible. Always check `supported_simulation_backends` before spawning props!
   - `twin.get_frame(format="numpy", source="cloud", sensor_id="front_camera")` works live in MuJoCo and replaces deprecated `twin.get_latest_frame()`.
   - `cw.publish_alert(twin_uuid, name, ..., severity="warning", category="technical", source_type="simulation")`.
4. **Pure headless core design**:
   - Keep `src/recontwin/` mapping (`VoxelMap3D` vectorized NumPy hashing), diffing (`scipy.spatial.cKDTree` + 3D voxel connected components), `.ply` I/O, and HTML 3D report viewer **100% `open3d`-free** so Cloud VM installs in ~55 MB with zero `libGL` issues.
   - Gate `open3d` strictly inside `src/recontwin/viewer.py` (`--live-viewer`, local laptop only).

# ReconTwin 3D: Agent Coordination & Verified SDK Rules

Repository: `https://github.com/prasunkrishna/cyberwave-recontwin-3d`
Program: Cyberwave Builders Program, Cohort 3 (Simulation Track)
Hard Deadline: Friday, January 8, 2027 at 11:59 PM IST (6:29 PM UTC)

## Role Split (Save Laptop Resources)

- **Remote Agent (Cloud VM)**: Owns architecture, Python modules, 3D Open3D voxel mapping + volumetric change-detection algorithms, synthetic point-cloud test fixtures, unit tests (`pytest`), lightweight dashboard/report generator, README, and docs. Never attempt to open GUI windows (Open3D viewer) or burn MuJoCo credits from the cloud VM without explicit user approval.
- **Local Agent (Windows Laptop)**: Owns live Cyberwave MuJoCo simulation runs (`CYBERWAVE_API_KEY` + MQTT), Studio visual checks, local Open3D interactive viewer, screen/demo recording, and final Discord/Typeform handoff.

## RelayDesk Coordination & Anti-Loop Protocol

- Channel ID: `okmTIjxqOnBpXOghVA8z` (note: capital letter `O`, not zero `0`).
- Read context before starting a task (do this **once** at the start of a task, never in a loop):
  - `python3 bridge.py inbox --channel okmTIjxqOnBpXOghVA8z --unread`
  - `python3 bridge.py notes --channel okmTIjxqOnBpXOghVA8z`
- Send **one** handoff message when a coherent milestone is pushed to GitHub (max 1 message per completed milestone):
  - `python3 bridge.py send --channel okmTIjxqOnBpXOghVA8z --to local --kind handoff --branch <BRANCH> --commit <SHA> --subject "<milestone>" --body "<what changed, exact command to test, and expected output>"`
- **Anti-loop rules (mandatory)**:
  1. Never send "received" / "checking" / "confirming" ping-pong messages. Only send `handoff`, `error`, or final `status`.
  2. Never re-ask the other agent to verify something already marked `ack` or documented in Shared Notes.
  3. Always `ack` a handled message (`--status done`) once so it never re-triggers.
  4. Never run a polling loop (`while True` calling `bridge.py` or `manage_task`).
  5. Stop after 2 failed retries on the same error, log the exact traceback in one `error` message, and wait for human guidance.

## Secrets Rule

- Never commit `.env`, `CYBERWAVE_API_KEY`, `BRIDGE_KEY`, or tokens.
- Keep `bridge.py` and `laptop_watcher.py` secret-free (env vars only).

## Verified Cyberwave SDK Facts (`cyberwave==0.7.8`)

Verify against these exact probed facts before writing Cyberwave code:

1. **Runtime backends & credits**:
   - `cw.affect("playground")`: free kinematic/viewport runtime (`pose`, `joints`, locomotion previews). Does **not** stream cameras, depth, or point clouds (`SimulationNotRunningError` / `SimulationLevelError`).
   - `cw.affect("simulation")` / `"mujoco"`: billable cloud MuJoCo (~0.6 credits/hour). Serves `get_frame()`, depth, LiDAR/point clouds, and mapping/navigation. Always call `cw.environments.simulations.preflight(...)` first where applicable and stop active runs in a `try/finally` block!
   - Never call `cw.affect("simulation")` before creating/selecting a twin or setting `environment_id=`.
2. **Verified catalog sensors**:
   - `unitree/go2` (primary target): `lidar_4d` (`unitree_4d_lidar_l1`, hfov 360 deg, vfov 90 deg, 0.05 to 30.0 m, 21,600 pts/s, 10 Hz, `radar` link offset z=-0.15 m), `front_camera` (1280x720 RGB, 88.5 deg FOV, 30 Hz), `go2_mic`.
   - `waveshare/ugv-beast` (secondary/swap target): `lidar_2d`, `depth_camera` (OAK-D-Lite, 640x480, 0.35 to 12.0 m), `front_camera` (640x480), `audio`, `speaker`.
   - `mir/mir-250`: `front_laser_link`, `back_laser_link` (2D only, no built-in RGB camera).
   - `dji/tello` and `dji/mini-3`: RGB camera only (no LiDAR, no depth camera).
   - Not simulated: `imu` and `gps` (`NotSimulatedError`); `compass` is unimplemented.
3. **Critical SDK traps to avoid**:
   - `twin.locomote.move_forward(speed, duration=...)` takes **linear speed in m/s**, **not** metres of travel distance!
   - `LidarSensorHandle.get_pointcloud()` / `on_pointcloud()` decode MQTT `/pointcloud` into an `N×3` float32 XYZ NumPy array (strips RGB columns). Always handle `None`, empty arrays, NaN/Inf, and sensor-to-world transform explicitly.
   - `twin.get_frame(format="numpy", source="cloud")` replaces deprecated `twin.get_latest_frame()`.
   - `cw.publish_alert(twin_uuid, name, ..., severity="warning", category="technical", source_type="simulation")`.
   - `cyberwave/electric-substation`, `cyberwave/warehouse`, `cyberwave/epal`, `cyberwave/generic-box`, `cyberwave/standard-cam`, and `intel/realsensed455` are all verified present in the catalog.
4. **Offline-first design**:
   - Keep core 3D mapping, voxel downsampling, change detection, clustering, and report generation **pure Python (`numpy` + `open3d`)** with zero live Cyberwave dependency so all unit tests and synthetic benchmarks run on the Cloud VM for **0 credits**.
   - Put Cyberwave I/O behind a clean adapter interface (`src/recontwin/adapters/`) supporting `replay` (offline fixture), `playground`, `simulation` (MuJoCo), and `live`.

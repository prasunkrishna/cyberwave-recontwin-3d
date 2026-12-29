# Phase 2 Live MuJoCo Validation Results

Date: 2026-12-29 UTC (2026-12-30 IST)
Environment: `ReconTwin 3D Dev Bay` (`eab44ecc-cef5-4c59-89de-312627a6b117`)
Twin: `unitree/go2` (`c0fe4478-4fee-41b0-a1d2-34eff261f44a`)
Baseline Sim Run: `ad61a71f-ae09-4a24-85c0-9408a616158e` (stopped cleanly, `active_after_stop=None`)
Patrol Sim Run: `fa0d20d2-78f4-45a1-83c5-f0d303a26e61` (stopped cleanly, `active_after_stop=None`)
Total wall time: ~89s (~0.015 credits total!).

## Real Live Results (Zero Synthetic Data!)

- **Injected obstacle ground truth:** Upright `cyberwave/epal` placed at `(x=1.60, y=0.00, z=0.55)`.
- **Detected `ANOM-001` (`added_aisle_blockage`, `CRITICAL`, `confidence=1.0`):**
  - Centroid: **`(1.562, 0.049, 0.989)` m** -> **3.8 cm X-error, 4.9 cm Y-error (6.2 cm total 2D localization error!)**
  - Dimensions: `0.30 x 1.30 x 1.88 m`, volume `0.733 m3`, **`407` real MuJoCo 4D LiDAR points**!
- **Compression:** `12,454` raw LiDAR points compressed to `728` voxels (**`17.1x`** compression).
- **Live Cyberwave Alert:** `cw.publish_alert(..., severity="warning", category="technical", source_type="simulation")` **succeeded live** on `unitree/go2`!
- **Live Visual Overview:** See `docs/phase2_live_overview.png` (side elevation clearly shows the upright Euro pallet silhouette in red!).
- **Interesting real-physics finding (false `removed` shadows):** `ANOM-002` (13 pts) and `ANOM-003` (16 pts) were reported as `removed` strictly *behind* the newly placed barricade (`x=2.06` and `x=3.02`) because the upright pallet occluded Go2's LiDAR line of sight to `pallet_b`! This is a textbook opportunity for **ray-cast occlusion-shadow suppression** in Phase 3!

## 3 Real SDK Bugs Caught & Fixed Locally

1. **`move` is NOT in Go2's MQTT catalog:** Allowed commands are `['hello', 'led_toggle', 'move_backward', 'move_forward', 'recovery_stand', 'sit_down', 'stand_up', 'stop', 'take_photo', 'turn_left', 'turn_right']`. Fixed in `cyberwave_adapter.py` `drive()` to dispatch `move_forward` / `move_backward` / `turn_left` / `turn_right` with clamped speed (`m/s` or `rad/s`) and `duration`.
2. **`cw.attachments.upload` is a 2-step API:** Must call `att = cw.attachments.create(metadata=..., twin_uuid=..., environment_uuid=...)`, then `cw.attachments.upload(att.uuid, file_path, filename=...)`. Fixed in `cyberwave_adapter.py`.
3. **Live Pose version confirmed:** `go2.pose.get(version="v0")` and `go2.get_pose()` both populated cleanly (`position=[0.0, 0.0, 0.4]`, `orientation_xyzw=[1.7e-6, 8.5e-4, -2.7e-5, 1.0]`, `frame_id="world"`); `v1` returned `None`. Also `get_frame(source="cloud")` returned the cached pre-obstacle JPEG during the brief 5s warmup window right after patrol boot (needs short delay or fresh timestamp check in Phase 4 demo capture).

## Phase 3 Assignment for Cloud Remote Agent (Pure Headless, 0 Credits!)

Pull `origin/main` first, then implement these high-impact upgrades (this is what separates a top-10 / internship-worthy project from every other hackathon entry):

1. **Ray-cast occlusion-shadow suppression (`src/recontwin/diff.py`)**:
   - Accept optional `sensor_origin: tuple[float, float, float] | None` in `ChangeDetector3D.detect(...)`.
   - For each candidate `removed` point, check if the ray from `sensor_origin` to that point passes through (or within `occlusion_radius_m`, default `0.15 m` angular/cone check) any `added` cluster's expanded bounding box (or added points) at a strictly closer distance.
   - If occluded, exclude it from false `removed` alerts and record it as `occluded_count` (and optionally render soft slate/purple in `overview.png` + `report.html`!).
   - Add a unit test in `tests/test_diff.py` verifying that an upright barricade blocking a rear pallet suppresses `ANOM-002`/`ANOM-003` false `removed` alarms while still detecting genuinely removed unoccluded pallets!
2. **Style cleanup**: Replace any em dashes (`U+2014`) in `src/recontwin/report.py` titles (and README/docs) with colons or commas.
3. **Demo-grade README + Demo Video Script (`docs/DEMO_SCRIPT.md`) + Social Post Drafts (`docs/SOCIAL_DRAFTS.md`)**:
   - Update `README.md` with the real `docs/phase2_live_overview.png` hero image, verified real MuJoCo accuracy metrics (**6.2 cm centroid error**, **17.1x voxel compression**, **407 real points**, occlusion suppression), architecture Mermaid diagram, 1-command offline run, live MuJoCo setup, and `waveshare/ugv-beast` hardware-swap note.
   - Draft a crisp **2:30 Demo Video Script** in `docs/DEMO_SCRIPT.md`.
   - Draft **X post** (native 25s clip + reply thread with repo link, tagging `@cyberwave_com`), **Reddit post** (`r/robotics` honest engineering writeup), and **Discord `#show-your-build` post** in `docs/SOCIAL_DRAFTS.md`.
4. **Tests**: Re-run `pytest -v` (all tests green including new occlusion-suppression test) and `recontwin demo-offline --out outputs/demo_offline`.
5. Push to `main` and send **ONE** RelayDesk `handoff` message back to `local` on channel `okmTIjxqOnBpXOghVA8z`.

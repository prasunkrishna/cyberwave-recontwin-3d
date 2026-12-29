# ReconTwin 3D: Social & Community Launch Drafts

All drafts avoid em dashes and stick strictly to verified Phase 0 to Phase 3 numbers.
Replace `<VIDEO_LINK>` and `<DISCORD_POST_URL>` before publishing.

---

## 1. X Post + Reply Thread (Post ~6:30 to 8:30 PM IST with Native 25s Clip)

**Main Tweet (attach native 25s 1080p screen recording showing live Go2 diff + occlusion suppression):**
> Built ReconTwin 3D on @cyberwave_com MuJoCo for Cohort 3.
>
> A Unitree Go2 maps an aisle with live 4D LiDAR, patrols again after a barricade drops, and catches the blockage with **6.2 cm 2D error** (407 real points, **17.1x voxel compression**).
>
> Best bug fixed: ray-AABB occlusion suppression killed 40/46 rear LiDAR shadow voxels (0 false removals).

**Reply 1 (repo + architecture details):**
> Code, real live MuJoCo fixtures, zero-CDN interactive 3D HTML report, and pytest suite (no Open3D needed in CI):
> https://github.com/prasunkrishna/cyberwave-recontwin-3d
>
> Runs on `unitree/go2` (`lidar_4d`) with a 1-flag swap to `waveshare/ugv-beast`, plus live `publish_alert` integration.
> Full demo video: <VIDEO_LINK>

---

## 2. Reddit Post (`r/robotics` - Honest Engineering Writeup)

**Title:** `I built a headless 3D voxel change detector for Unitree Go2 in MuJoCo: 6.2 cm error and ray-AABB shadow suppression (NumPy + SciPy)`

**Body:**
> Most patrol robot demos rely on 2D RGB frame diffs or VLM prompts, which struggle when lighting changes or when you need actual metric volume/coordinates of a blocked aisle.
>
> For the Cyberwave Builders Program (Simulation Track), I upgraded a college voxel mapper into **ReconTwin 3D**: an autonomous 3D change-detection pipeline running against a simulated `unitree/go2` (`lidar_4d` at ~10 Hz) in cloud MuJoCo.
>
> **How it works (and why I skipped Open3D in core):**
> - Pure `numpy` + `scipy` core (`~55 MB` install on Linux CI vs. `400+ MB` for Open3D, zero `libGL` headaches). Open3D is only an optional local desktop viewer.
> - Vectorized integer voxel hashing (`0.08 m` voxels) with exact running centroids.
> - `scipy.spatial.cKDTree` nearest-neighbor differencing + O(N) 26-connected 3D voxel BFS clustering.
> - `ScanFreshnessGate`: BLAKE2b cloud hashing, monotonic timestamps, and pose-skew rejection (`<= 0.25 s`) to prevent stale frames from painting ghost walls.
> - Zero-CDN standalone HTML5 3D report (`report.html`) + headless matplotlib overview PNG.
>
> **Live MuJoCo results (upright Euro pallet dropped at `x=1.60, y=0.00 m`):**
> - Detected at `(1.562, 0.049) m` -> **6.2 cm total 2D error**, `407` real `lidar_4d` points, `0.733 m3`.
> - Compressed `12,454` raw points into `728` voxels (**17.1x compression**).
> - **The real-physics surprise:** Our first live run flagged two fake `removed` clusters (`ANOM-002`, `ANOM-003`) behind the new pallet because the barricade blocked the Go2's LiDAR line of sight. Adding a vectorized 3D ray-AABB occlusion filter from `sensor_origin` suppressed **40 of 46 shadow voxels** (zero false removals) while keeping unoccluded removed pallets intact.
>
> **Repo (MIT-friendly structure, real recorded `.npz` fixtures, and passing offline `pytest` suite):**
> https://github.com/prasunkrishna/cyberwave-recontwin-3d
>
> Demo clip: <VIDEO_LINK>
>
> Happy to share the SDK quirks we hit on `cyberwave==0.7.8` (like `generic-box` failing MuJoCo preflight and `twin.lidar.on_pointcloud` vs `cw.on_pointcloud`) if anyone else is building on it.

---

## 3. Discord `#show-your-build` Post (Include Cohort Tag!)

> **ReconTwin 3D [Cohort 3 - Simulation Track]**
> Autonomous 3D voxel mapping and volumetric change detection on `unitree/go2` (`lidar_4d` + RGB), hardware-swappable to `waveshare/ugv-beast`.
>
> **Live MuJoCo Numbers:**
> - Upright `cyberwave/epal` at `(1.60, 0.00) m` -> localized at `(1.562, 0.049) m` (**6.2 cm 2D error**, `407` real `lidar_4d` pts, `0.733 m3`)
> - `12,454` raw pts -> `728` voxels (**17.1x compression**)
> - Ray-AABB occlusion suppression killed **40/46 rear shadow voxels** (0 false `removed` alerts while keeping unoccluded removals)
> - Live `publish_alert(..., source_type="simulation")` verified, total MuJoCo spend ~0.015 credits
> - Pure headless `numpy` + `scipy` core + zero-CDN HTML5 3D report + optional Open3D live viewer
>
> **Repo:** https://github.com/prasunkrishna/cyberwave-recontwin-3d
> **Demo (<2:45):** <VIDEO_LINK>
>
> *(Attach `docs/phase2_live_overview.png` or the short demo video directly to the Discord message.)*

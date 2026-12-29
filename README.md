# ReconTwin 3D

Autonomous 3D voxel mapping and volumetric change-detection digital twin built on **Cyberwave** for the **Cyberwave Builders Program (Cohort 3, Simulation Track)**.

> Status: Pre-start setup complete. Implementation plan under review before coding begins.

## Planned Architecture (Summary)
- Adapts a NumPy + Open3D voxel-downsampled 3D point-cloud mapper into an autonomous Cyberwave inspection agent (`unitree/go2` with 4D LiDAR + HD RGB camera, hardware-swappable to `waveshare/ugv-beast`).
- Compares live patrol 3D scans against a baseline digital-twin scan to detect added/moved/missing obstacles, classifies anomaly clusters with captured RGB frames, raises Cyberwave alerts (`publish_alert`) + evidence attachments, and exports an inspection report with coverage/accuracy metrics.
- Offline-first unit tests and synthetic replay mode run with zero simulation credit burn; live runs switch cleanly via `cw.affect("playground" | "simulation" | "live")`.

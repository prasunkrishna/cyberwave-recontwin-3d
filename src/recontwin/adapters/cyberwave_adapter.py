"""Production cyberwave==0.7.8 adapter implementing all verified Phase 0 SDK guards."""

from __future__ import annotations

import logging
import os
import queue
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from recontwin.adapters.base import ScanFreshnessGate
from recontwin.geometry import GO2_LIDAR_OFFSET_XYZW, GO2_LIDAR_OFFSET_XYZ
from recontwin.models import AnomalyCluster, Pose3D, ScanPacket

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class RobotProfile:
    """Sensor and velocity profile for a supported Cyberwave robot asset."""

    registry_id: str
    lidar_sensor_id: str
    camera_sensor_id: str
    lidar_offset_xyz: tuple[float, float, float]
    lidar_offset_xyzw: tuple[float, float, float, float]
    max_linear_mps: float
    max_angular_rps: float
    min_range_m: float = 0.05
    max_range_m: float = 30.0


ROBOT_PROFILES: dict[str, RobotProfile] = {
    "unitree/go2": RobotProfile(
        registry_id="unitree/go2",
        lidar_sensor_id="lidar_4d",
        camera_sensor_id="front_camera",
        lidar_offset_xyz=GO2_LIDAR_OFFSET_XYZ,
        lidar_offset_xyzw=GO2_LIDAR_OFFSET_XYZW,
        max_linear_mps=0.6,
        max_angular_rps=0.8,
        min_range_m=0.05,
        max_range_m=30.0,
    ),
    "waveshare/ugv-beast": RobotProfile(
        registry_id="waveshare/ugv-beast",
        lidar_sensor_id="lidar_2d",
        camera_sensor_id="front_camera",
        lidar_offset_xyz=(0.0, 0.0, 0.10),
        lidar_offset_xyzw=(0.0, 0.0, 0.0, 1.0),
        max_linear_mps=0.35,
        max_angular_rps=0.75,
        min_range_m=0.05,
        max_range_m=12.0,
    ),
}


def get_robot_profile(name: str) -> RobotProfile:
    """Look up a verified robot profile by registry ID."""
    if name not in ROBOT_PROFILES:
        supported = ", ".join(sorted(ROBOT_PROFILES.keys()))
        raise ValueError(f"Unsupported robot profile {name!r}. Supported: {supported}")
    return ROBOT_PROFILES[name]


def check_asset_mujoco_compatible(asset: Any, backend: str = "mujoco") -> tuple[bool, list[str]]:
    """Verify an asset declares support for the target simulation backend.

    Phase 0 caught that `cyberwave/generic-box` supports only `['playground']`,
    which triggers HTTP 400 when starting MuJoCo.
    """
    backends: list[str] = []
    if isinstance(asset, dict):
        raw = asset.get("supported_simulation_backends") or []
        backends = [str(b) for b in raw]
    else:
        raw = getattr(asset, "supported_simulation_backends", None) or []
        backends = [str(b) for b in raw]
    if not backends:
        return False, []
    return backend in backends, backends


def extract_pose_from_view(pose_view: Any, timestamp: float | None = None) -> Pose3D | None:
    """Safely extract Pose3D from a Cyberwave PoseView (v0 or v1).

    Verified Phase 0 findings:
    - `frame_id()`, `translation_dict()`, and `orientation_dict()` are methods, not attributes.
    - `PoseView.position` / `orientation` may be `None` even when `PoseView.pose.position`
      holds live Vector3d / Quaterniond feedback (observed in `v0` during Phase 0).
    - Never fabricate a zero pose when feedback is absent.
    """
    if pose_view is None:
        return None

    pos_tuple: tuple[float, float, float] | None = None
    ori_tuple: tuple[float, float, float, float] | None = None

    # 1. Preferred method API: translation_dict() / orientation_dict()
    try:
        t_fn = getattr(pose_view, "translation_dict", None)
        o_fn = getattr(pose_view, "orientation_dict", None)
        t_dict = t_fn() if callable(t_fn) else None
        o_dict = o_fn() if callable(o_fn) else None
        if isinstance(t_dict, dict) and {"x", "y", "z"}.issubset(t_dict.keys()):
            pos_tuple = (float(t_dict["x"]), float(t_dict["y"]), float(t_dict["z"]))
        if isinstance(o_dict, dict) and {"x", "y", "z", "w"}.issubset(o_dict.keys()):
            ori_tuple = (
                float(o_dict["x"]),
                float(o_dict["y"]),
                float(o_dict["z"]),
                float(o_dict["w"]),
            )
    except Exception:
        pass

    # 2. Fallback: nested PoseView.pose (Vector3d / Quaterniond from Phase 0 v0)
    if pos_tuple is None or ori_tuple is None:
        nested = getattr(pose_view, "pose", None)
        if nested is not None:
            p = getattr(nested, "position", None)
            o = getattr(nested, "orientation", None)
            if pos_tuple is None and p is not None and all(hasattr(p, k) for k in ("x", "y", "z")):
                pos_tuple = (float(p.x), float(p.y), float(p.z))
            if ori_tuple is None and o is not None and all(hasattr(o, k) for k in ("x", "y", "z", "w")):
                ori_tuple = (float(o.x), float(o.y), float(o.z), float(o.w))

    # 3. Direct attributes
    if pos_tuple is None or ori_tuple is None:
        p = getattr(pose_view, "position", None)
        o = getattr(pose_view, "orientation", None)
        if pos_tuple is None and p is not None:
            if isinstance(p, dict) and {"x", "y", "z"}.issubset(p.keys()):
                pos_tuple = (float(p["x"]), float(p["y"]), float(p["z"]))
            elif all(hasattr(p, k) for k in ("x", "y", "z")):
                pos_tuple = (float(p.x), float(p.y), float(p.z))
        if ori_tuple is None and o is not None:
            if isinstance(o, dict) and {"x", "y", "z", "w"}.issubset(o.keys()):
                ori_tuple = (float(o["x"]), float(o["y"]), float(o["z"]), float(o["w"]))
            elif all(hasattr(o, k) for k in ("x", "y", "z", "w")):
                ori_tuple = (float(o.x), float(o.y), float(o.z), float(o.w))

    if pos_tuple is None or ori_tuple is None:
        return None

    frame_id = "world"
    try:
        fid_fn = getattr(pose_view, "frame_id", None)
        fid = fid_fn() if callable(fid_fn) else fid_fn
        if isinstance(fid, str) and fid:
            frame_id = fid
    except Exception:
        pass

    return Pose3D(
        position=pos_tuple,
        orientation_xyzw=ori_tuple,
        timestamp=float(time.monotonic() if timestamp is None else timestamp),
        frame_id=frame_id,
    )


def clamp_velocity(value: float, limit: float) -> float:
    """Clamp a commanded speed into [-limit, +limit]."""
    lim = abs(float(limit))
    return float(max(-lim, min(lim, float(value))))


class CyberwaveAdapter:
    """Live Cyberwave SDK adapter (runs on local laptop with CYBERWAVE_API_KEY + MQTT).

    All `cyberwave` imports are lazy so the headless core never requires live SDK access.
    """

    def __init__(
        self,
        environment_id: str | None = None,
        twin_uuid: str | None = None,
        robot_profile: str = "unitree/go2",
        runtime_mode: str = "simulation",
        max_sim_duration_s: int = 300,
        max_pose_skew_s: float = 0.25,
        max_scan_age_s: float = 1.5,
        api_key: str | None = None,
    ) -> None:
        self.profile = get_robot_profile(robot_profile)
        self.environment_id = environment_id or os.environ.get("CYBERWAVE_ENVIRONMENT_ID")
        self.twin_uuid = twin_uuid or os.environ.get("CYBERWAVE_TWIN_UUID")
        self.runtime_mode = runtime_mode
        self.max_sim_duration_s = int(max_sim_duration_s)
        self.api_key = api_key or os.environ.get("CYBERWAVE_API_KEY")

        self.gate = ScanFreshnessGate(
            max_pose_skew_s=max_pose_skew_s,
            max_scan_age_s=max_scan_age_s,
            min_range_m=self.profile.min_range_m,
            max_range_m=self.profile.max_range_m,
        )

        self._cw: Any = None
        self._twin: Any = None
        self._sim: Any = None
        self._lidar_handle: Any = None
        self._scan_queue: queue.Queue[tuple[np.ndarray, float, int]] = queue.Queue(maxsize=32)
        self._seq_counter: int = 0
        self._seq_lock = threading.Lock()
        self._started_sim: bool = False

    def _on_pointcloud(self, points: Any) -> None:
        ts = time.monotonic()
        with self._seq_lock:
            self._seq_counter += 1
            seq = self._seq_counter
        try:
            arr = np.asarray(points, dtype=np.float32)
        except Exception:
            return
        if self._scan_queue.full():
            try:
                self._scan_queue.get_nowait()
            except queue.Empty:
                pass
        try:
            self._scan_queue.put_nowait((arr, ts, seq))
        except queue.Full:
            pass

    def _verify_environment_assets(self) -> None:
        if self.runtime_mode not in {"simulation", "mujoco"} or self._cw is None or not self.environment_id:
            return
        try:
            preflight = self._cw.environments.simulations.preflight(
                self.environment_id,
                backend="mujoco",
            )
            if isinstance(preflight, dict):
                eligible = bool(preflight.get("eligible", True))
                blocking = preflight.get("blocking_assets") or []
            else:
                eligible = bool(getattr(preflight, "eligible", True))
                blocking = getattr(preflight, "blocking_assets", []) or []
            if not eligible or blocking:
                raise RuntimeError(
                    f"MuJoCo preflight failed for env {self.environment_id}: "
                    f"eligible={eligible}, blocking_assets={blocking}"
                )
        except AttributeError:
            logger.warning("SDK preflight API unavailable; continuing with caution.")

    def _attach_lidar_subscription(self) -> None:
        """Subscribe via twin sensor handle (NOT cw.on_pointcloud, which got 0 events in Phase 0)."""
        lidar = getattr(self._twin, "lidar", None)
        if lidar is not None and callable(getattr(lidar, "on_pointcloud", None)):
            lidar.on_pointcloud(self._on_pointcloud)
            self._lidar_handle = lidar
            return

        # Verified import path in cyberwave==0.7.8
        from cyberwave.twin.sensors.lidar import LidarSensorHandle

        handle = LidarSensorHandle(self._twin, self.profile.lidar_sensor_id)
        handle.on_pointcloud(self._on_pointcloud)
        self._lidar_handle = handle

    def _resolve_active_simulation_ids(self) -> list[str]:
        if self._cw is None or not self.environment_id:
            return []
        sims_mgr = getattr(getattr(self._cw, "environments", None), "simulations", None)
        if sims_mgr is None or not callable(getattr(sims_mgr, "list", None)):
            return []
        ids: list[str] = []
        try:
            for item in sims_mgr.list(self.environment_id) or []:
                status = str(
                    item.get("status", "") if isinstance(item, dict) else getattr(item, "status", "")
                ).lower()
                sim_id = (
                    item.get("uuid") or item.get("id")
                    if isinstance(item, dict)
                    else getattr(item, "uuid", None) or getattr(item, "id", None)
                )
                if sim_id and status not in {"stopped", "failed", "completed", "cancelled"}:
                    ids.append(str(sim_id))
        except Exception as exc:
            logger.warning("Could not list active simulations for %s: %s", self.environment_id, exc)
        return ids

    def start(self) -> None:
        if not self.api_key:
            raise RuntimeError("CYBERWAVE_API_KEY is required for live Cyberwave execution")
        if not self.environment_id or not self.twin_uuid:
            raise RuntimeError(
                "Both CYBERWAVE_ENVIRONMENT_ID and CYBERWAVE_TWIN_UUID must be resolved "
                "before calling cw.affect()"
            )

        # Avoid missing teleop controller policy failures during simulation driving
        os.environ.setdefault("CYBERWAVE_SDK_AUTO_ATTACH_CONTROLLER", "1")

        import cyberwave

        self._cw = cyberwave.Cyberwave(api_key=self.api_key)

        # 1. Resolve twin & environment BEFORE cw.affect(...)
        # Always pass twin_id/environment_id by keyword (positional arg 1 is asset_key!)
        self._twin = self._cw.twin(
            twin_id=self.twin_uuid,
            environment_id=self.environment_id,
        )
        self._verify_environment_assets()

        # 2. Switch runtime backend cleanly (duration capped server-side)
        if self.runtime_mode in {"simulation", "mujoco"}:
            active_handle = None
            sims_mgr = self._cw.environments.simulations
            if callable(getattr(sims_mgr, "get_active", None)):
                active_handle = sims_mgr.get_active(self.environment_id)
            if active_handle is None:
                active_handle = sims_mgr.start(
                    self.environment_id,
                    backend="mujoco",
                    duration=float(self.max_sim_duration_s),
                    stream_data=True,
                )
                self._started_sim = True
            if callable(getattr(active_handle, "wait_until_active", None)):
                active_handle.wait_until_active(timeout=120.0, poll=2.0)
            self._sim = getattr(active_handle, "simulation_id", None)
            self._cw.affect("simulation", environment_id=self.environment_id)
            if self._sim is None:
                active = self._resolve_active_simulation_ids()
                self._sim = active[0] if active else None
        elif self.runtime_mode == "playground":
            self._cw.affect("playground", environment_id=self.environment_id)
        elif self.runtime_mode == "live":
            self._cw.affect("live", environment_id=self.environment_id)
        else:
            raise ValueError(f"Unknown runtime_mode: {self.runtime_mode!r}")

        # 3. Subscribe strictly via twin.lidar.on_pointcloud (never get_pointcloud stale fallback)
        if self.runtime_mode != "playground":
            self._attach_lidar_subscription()

    def get_pose(self, timeout_s: float = 0.5) -> Pose3D | None:
        """Query PoseHandle (v0 first per Phase 0 probe, then v1 fallback)."""
        if self._twin is None:
            return None
        pose_handle = getattr(self._twin, "pose", None)
        now = time.monotonic()
        if pose_handle is not None and callable(getattr(pose_handle, "get", None)):
            for version in ("v0", "v1"):
                try:
                    view = pose_handle.get(timeout=timeout_s, version=version)
                    parsed = extract_pose_from_view(view, timestamp=now)
                    if parsed is not None:
                        return parsed
                except TypeError:
                    try:
                        view = pose_handle.get(version=version)
                        parsed = extract_pose_from_view(view, timestamp=now)
                        if parsed is not None:
                            return parsed
                    except Exception:
                        continue
                except Exception:
                    continue

        get_pose_fn = getattr(self._twin, "get_pose", None)
        if callable(get_pose_fn):
            try:
                view = get_pose_fn()
                return extract_pose_from_view(view, timestamp=now)
            except Exception:
                return None
        return None

    def wait_fresh_scan(self, timeout_s: float = 5.0) -> ScanPacket | None:
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            try:
                points, arrival_ts, seq = self._scan_queue.get(timeout=min(0.25, remaining))
            except queue.Empty:
                continue
            pose = self.get_pose()
            clean, reason = self.gate.check(
                points,
                timestamp=arrival_ts,
                pose=pose,
                seq=seq,
                now_timestamp=time.monotonic(),
            )
            if clean is None or pose is None or reason != "ok":
                continue
            return ScanPacket(
                points_xyz=clean,
                pose=pose,
                seq=seq,
                timestamp=arrival_ts,
                source=self.runtime_mode,
                sensor_offset_xyz=self.profile.lidar_offset_xyz,
                sensor_offset_xyzw=self.profile.lidar_offset_xyzw,
                in_world_frame=False,
            )
        return None

    def get_rgb_frame(self) -> np.ndarray | None:
        if self._twin is None:
            return None
        try:
            frame = self._twin.get_frame(
                format="numpy",
                source="cloud",
                sensor_id=self.profile.camera_sensor_id,
            )
            return None if frame is None else np.asarray(frame)
        except Exception as exc:
            logger.warning("Failed to capture RGB frame: %s", exc)
            return None

    def drive(self, linear_x_mps: float, angular_z_rps: float, duration_s: float) -> None:
        """Drive using Go2's verified MQTT catalog commands (no generic 'move' command!).

        Live Phase 2 MuJoCo findings on unitree/go2:
        - Allowed commands: hello, led_toggle, move_backward, move_forward, recovery_stand,
          sit_down, stand_up, stop, take_photo, turn_left, turn_right.
        - Generic command 'move' is rejected by the twin MQTT catalog.
        - move_forward/move_backward take speed (m/s), NOT metres.
        - turn_left/turn_right take speed (rad/s) as abs() with direction in command name.
        """
        if self._twin is None:
            raise RuntimeError("Adapter not started")
        locomotion = getattr(self._twin, "locomotion", None)
        if locomotion is None:
            raise RuntimeError(f"Twin {type(self._twin).__name__} exposes no `locomotion` capability")

        vx = clamp_velocity(linear_x_mps, self.profile.max_linear_mps)
        wz = clamp_velocity(angular_z_rps, self.profile.max_angular_rps)
        dur = max(0.05, min(float(duration_s), 5.0))
        try:
            if abs(vx) >= abs(wz) and abs(vx) > 1e-3:
                if vx > 0:
                    locomotion.move_forward(abs(vx), duration=dur)
                else:
                    locomotion.move_backward(abs(vx), duration=dur)
            elif abs(wz) > 1e-3:
                if wz > 0:
                    locomotion.turn_left(abs(wz), duration=dur)
                else:
                    locomotion.turn_right(abs(wz), duration=dur)
        finally:
            self.stop()

    def stop(self) -> None:
        if self._twin is None:
            return
        locomotion = getattr(self._twin, "locomotion", None)
        if locomotion is None:
            return
        stop_fn = getattr(locomotion, "stop", None)
        if callable(stop_fn):
            try:
                stop_fn()
            except Exception:
                pass

    def publish_alert(self, cluster: AnomalyCluster) -> dict[str, Any] | None:
        if self._cw is None or not self.twin_uuid:
            return None
        source_type = "simulation" if self.runtime_mode in {"simulation", "mujoco"} else "live"
        severity = cluster.severity if cluster.severity in {"info", "warning", "critical"} else "warning"
        desc = (
            f"{cluster.change_type.upper()} {cluster.label} at "
            f"({cluster.centroid[0]:.2f}, {cluster.centroid[1]:.2f}, {cluster.centroid[2]:.2f}) m, "
            f"size {cluster.size_m[0]:.2f}x{cluster.size_m[1]:.2f}x{cluster.size_m[2]:.2f} m, "
            f"volume {cluster.volume_m3:.3f} m3 ({cluster.point_count} pts)."
        )
        res = self._cw.publish_alert(
            self.twin_uuid,
            f"ReconTwin {cluster.id}: {cluster.label}",
            description=desc,
            severity=severity,
            category="technical",
            source_type=source_type,
        )
        return res if isinstance(res, dict) else {"result": repr(res)}

    def upload_evidence(self, path: str | Path, cluster: AnomalyCluster) -> dict[str, Any] | None:
        """Two-step verified cyberwave==0.7.8 attachment API: create() then upload(uuid, file)."""
        if self._cw is None:
            return None
        attachments = getattr(self._cw, "attachments", None)
        if attachments is None:
            return None
        p = Path(path)
        if not p.exists():
            return None
        create_fn = getattr(attachments, "create", None)
        upload_fn = getattr(attachments, "upload", None)
        if callable(create_fn) and callable(upload_fn):
            try:
                att = create_fn(
                    metadata={"cluster_id": cluster.id, "label": cluster.label},
                    twin_uuid=self.twin_uuid,
                    environment_uuid=self.environment_id,
                )
                att_id = getattr(att, "uuid", None) or (att.get("uuid") if isinstance(att, dict) else None)
                if not att_id:
                    return None
                res = upload_fn(str(att_id), str(p), filename=p.name)
                return res if isinstance(res, dict) else {"attachment_id": str(att_id), "result": repr(res)}
            except Exception as exc:
                logger.warning("Two-step attachment upload failed: %s", exc)
        return None

    def close(self) -> None:
        try:
            self.stop()
        finally:
            if self._started_sim and self._cw is not None and self.environment_id:
                sims_mgr = getattr(getattr(self._cw, "environments", None), "simulations", None)
                stop_fn = getattr(sims_mgr, "stop", None) if sims_mgr is not None else None
                if callable(stop_fn):
                    sim_ids = [self._sim] if isinstance(self._sim, str) else []
                    for sid in self._resolve_active_simulation_ids():
                        if sid not in sim_ids:
                            sim_ids.append(sid)
                    for sid in sim_ids:
                        try:
                            stop_fn(self.environment_id, sid)
                        except Exception as exc:
                            logger.warning("Failed to stop MuJoCo simulation %s cleanly: %s", sid, exc)
                self._started_sim = False
                self._sim = None
            disconnect_fn = getattr(self._cw, "disconnect", None) if self._cw is not None else None
            if callable(disconnect_fn):
                try:
                    disconnect_fn()
                except Exception:
                    pass

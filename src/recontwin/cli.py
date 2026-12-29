"""CLI entry point for ReconTwin 3D offline demos, diffing, probing, and live scans."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Sequence

import numpy as np

from recontwin.adapters.replay import ReplayAdapter
from recontwin.classifier import OptionalVLMClassifier, annotate_evidence_image
from recontwin.diff import ChangeDetector3D, summarize_anomalies
from recontwin.geometry import read_ply, write_ply
from recontwin.mapper import VoxelMap3D
from recontwin.models import MissionMetrics
from recontwin.report import generate_html_report, generate_overview_png

_DEFAULT_FIXTURE_DIR = Path("fixtures/synthetic")


def _ingest_fixture(
    fixture_path: Path,
    voxel_size: float = 0.08,
    max_pose_skew_s: float = 0.25,
) -> tuple[VoxelMap3D, ReplayAdapter]:
    adapter = ReplayAdapter(fixture_path=fixture_path, max_pose_skew_s=max_pose_skew_s)
    adapter.start()
    voxel_map = VoxelMap3D(voxel_size=voxel_size)
    while True:
        scan = adapter.wait_fresh_scan()
        if scan is None:
            break
        voxel_map.add_scan(scan)
    return voxel_map, adapter


def run_demo_offline(
    out_dir: Path,
    fixture_dir: Path = _DEFAULT_FIXTURE_DIR,
    voxel_size: float = 0.08,
    threshold_m: float = 0.20,
    cluster_eps_m: float = 0.35,
    min_cluster_points: int = 12,
    min_z: float = 0.12,
    enable_vlm: bool = False,
    live_viewer: bool = False,
) -> MissionMetrics:
    """Execute full offline baseline-vs-patrol pipeline and emit all report artifacts."""
    t0 = time.perf_counter()
    baseline_fixture = fixture_dir / "baseline.npz"
    patrol_fixture = fixture_dir / "patrol_with_obstacle.npz"

    if not baseline_fixture.exists() or not patrol_fixture.exists():
        raise FileNotFoundError(
            f"Missing synthetic fixtures in {fixture_dir}. "
            "Run: python3 scripts/generate_synthetic_fixture.py"
        )

    base_map, base_adapter = _ingest_fixture(baseline_fixture, voxel_size=voxel_size)
    patrol_map, patrol_adapter = _ingest_fixture(patrol_fixture, voxel_size=voxel_size)

    base_pts = base_map.to_array()
    patrol_pts = patrol_map.to_array()

    detector = ChangeDetector3D(
        threshold_m=threshold_m,
        cluster_eps_m=cluster_eps_m,
        min_cluster_points=min_cluster_points,
        min_z=min_z,
    )
    clusters, added_pts, removed_pts = detector.detect(base_pts, patrol_pts)

    out_dir.mkdir(parents=True, exist_ok=True)
    evidence_dir = out_dir / "evidence"
    evidence_map: dict[str, Path] = {}
    classifier = OptionalVLMClassifier(enabled=enable_vlm)
    phase0_rgb = Path("fixtures/phase0_front_camera.jpg")
    fallback_rgb = patrol_adapter.get_rgb_frame()

    for c in clusters:
        c.label = classifier.classify(c)
        rgb_src = fallback_rgb if fallback_rgb is not None else (phase0_rgb if phase0_rgb.exists() else None)
        ev_path = evidence_dir / f"{c.id.lower()}.png"
        annotate_evidence_image(rgb_src, c, ev_path)
        c.evidence_image_path = str(ev_path.relative_to(out_dir))
        evidence_map[c.id] = ev_path
        patrol_adapter.publish_alert(c)
        patrol_adapter.upload_evidence(ev_path, c)

    added_count, removed_count = summarize_anomalies(clusters)
    duration_s = time.perf_counter() - t0
    raw_total = base_map.raw_points + patrol_map.raw_points
    voxel_total = base_map.voxel_count + patrol_map.voxel_count
    metrics = MissionMetrics(
        raw_points=raw_total,
        voxel_points=voxel_total,
        compression_ratio=float(raw_total) / float(max(1, voxel_total)),
        coverage_m2=max(base_map.coverage_area_m2(), patrol_map.coverage_area_m2()),
        duration_s=duration_s,
        stale_dropped=base_adapter.gate.stale_dropped + patrol_adapter.gate.stale_dropped,
        duplicate_dropped=base_adapter.gate.duplicate_dropped + patrol_adapter.gate.duplicate_dropped,
        pose_skew_dropped=base_adapter.gate.pose_skew_dropped + patrol_adapter.gate.pose_skew_dropped,
        nan_dropped=base_map.nan_or_range_dropped
        + patrol_map.nan_or_range_dropped
        + base_adapter.gate.nan_dropped
        + patrol_adapter.gate.nan_dropped,
        added_count=added_count,
        removed_count=removed_count,
        baseline_voxels=base_map.voxel_count,
        patrol_voxels=patrol_map.voxel_count,
        voxel_size_m=voxel_size,
        change_threshold_m=threshold_m,
        robot_profile="unitree/go2",
        runtime_mode="replay",
    )

    write_ply(out_dir / "baseline.ply", base_pts, colors=(34, 211, 238))
    write_ply(out_dir / "patrol.ply", patrol_pts, colors=(148, 163, 184))
    write_ply(out_dir / "added.ply", added_pts, colors=(239, 68, 68))
    write_ply(out_dir / "removed.ply", removed_pts, colors=(250, 204, 21))

    (out_dir / "anomalies.json").write_text(
        json.dumps([c.to_dict() for c in clusters], indent=2),
        encoding="utf-8",
    )
    (out_dir / "metrics.json").write_text(
        json.dumps(metrics.to_dict(), indent=2),
        encoding="utf-8",
    )
    generate_overview_png(
        base_pts,
        patrol_pts,
        added_pts,
        removed_pts,
        clusters,
        metrics,
        out_dir / "overview.png",
    )
    generate_html_report(
        base_pts,
        patrol_pts,
        added_pts,
        removed_pts,
        clusters,
        metrics,
        out_dir / "report.html",
        evidence_images=evidence_map,
    )

    if live_viewer:
        from recontwin.viewer import launch_open3d_viewer

        launch_open3d_viewer(base_pts, added_pts, removed_pts, clusters)

    return metrics


def _cmd_demo_offline(args: argparse.Namespace) -> int:
    metrics = run_demo_offline(
        out_dir=Path(args.out),
        fixture_dir=Path(args.fixtures),
        voxel_size=args.voxel_size,
        threshold_m=args.threshold,
        cluster_eps_m=args.cluster_eps,
        min_cluster_points=args.min_points,
        min_z=args.min_z,
        enable_vlm=args.vlm,
        live_viewer=args.live_viewer,
    )
    print(json.dumps(metrics.to_dict(), indent=2))
    print(f"Artifacts written to: {Path(args.out).resolve()}")
    return 0


def _cmd_diff(args: argparse.Namespace) -> int:
    base_pts, _ = read_ply(args.baseline)
    patrol_pts, _ = read_ply(args.patrol)
    sensor_origin = None
    if args.sensor_origin:
        parts = [float(v.strip()) for v in args.sensor_origin.split(",")]
        if len(parts) != 3:
            raise ValueError("--sensor-origin must be 'x,y,z'")
        sensor_origin = (parts[0], parts[1], parts[2])
    detector = ChangeDetector3D(
        threshold_m=args.threshold,
        cluster_eps_m=args.cluster_eps,
        min_cluster_points=args.min_points,
        min_z=args.min_z,
    )
    clusters, added_pts, removed_pts = detector.detect(
        base_pts,
        patrol_pts,
        sensor_origin=sensor_origin,
    )
    added_count, removed_count = summarize_anomalies(clusters)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    metrics = MissionMetrics(
        raw_points=int(base_pts.shape[0] + patrol_pts.shape[0]),
        voxel_points=int(base_pts.shape[0] + patrol_pts.shape[0]),
        compression_ratio=1.0,
        coverage_m2=0.0,
        duration_s=0.0,
        stale_dropped=0,
        added_count=added_count,
        removed_count=removed_count,
        occluded_count=detector.last_occluded_count,
        baseline_voxels=int(base_pts.shape[0]),
        patrol_voxels=int(patrol_pts.shape[0]),
        change_threshold_m=args.threshold,
        runtime_mode="diff-cli",
    )
    (out_dir / "anomalies.json").write_text(
        json.dumps([c.to_dict() for c in clusters], indent=2),
        encoding="utf-8",
    )
    (out_dir / "metrics.json").write_text(
        json.dumps(metrics.to_dict(), indent=2),
        encoding="utf-8",
    )
    generate_html_report(
        base_pts,
        patrol_pts,
        added_pts,
        removed_pts,
        clusters,
        metrics,
        out_dir / "report.html",
        occluded_pts=detector.last_occluded_points,
    )
    generate_overview_png(
        base_pts,
        patrol_pts,
        added_pts,
        removed_pts,
        clusters,
        metrics,
        out_dir / "overview.png",
        occluded_pts=detector.last_occluded_points,
    )
    print(
        f"Detected {added_count} added, {removed_count} removed "
        f"(suppressed {detector.last_occluded_count} occluded pts) -> {out_dir}"
    )
    return 0


def _cmd_live_scan(args: argparse.Namespace) -> int:
    from recontwin.adapters.cyberwave_adapter import CyberwaveAdapter

    adapter = CyberwaveAdapter(
        environment_id=args.env_id,
        twin_uuid=args.twin_uuid,
        robot_profile=args.robot,
        runtime_mode=args.mode,
        max_sim_duration_s=args.max_duration,
    )
    voxel_map = VoxelMap3D(voxel_size=args.voxel_size)
    out_path = Path(args.out)
    try:
        adapter.start()
        deadline = time.monotonic() + float(args.capture_seconds)
        while time.monotonic() < deadline:
            scan = adapter.wait_fresh_scan(timeout_s=2.0)
            if scan is not None:
                voxel_map.add_scan(scan)
        voxel_map.save_ply(out_path)
        print(
            f"Saved {voxel_map.voxel_count} voxels from {voxel_map.scan_count} scans "
            f"(stale={adapter.gate.stale_dropped}, dup={adapter.gate.duplicate_dropped}, "
            f"skew={adapter.gate.pose_skew_dropped}) -> {out_path}"
        )
    finally:
        adapter.close()
    return 0


def _cmd_probe(args: argparse.Namespace) -> int:
    from recontwin.adapters.cyberwave_adapter import CyberwaveAdapter

    adapter = CyberwaveAdapter(
        environment_id=args.env_id,
        twin_uuid=args.twin_uuid,
        robot_profile=args.robot,
        runtime_mode=args.mode,
        max_sim_duration_s=args.max_duration,
    )
    try:
        adapter.start()
        pose = adapter.get_pose()
        scan = adapter.wait_fresh_scan(timeout_s=8.0)
        rgb = adapter.get_rgb_frame()
        print(
            json.dumps(
                {
                    "robot": args.robot,
                    "mode": args.mode,
                    "pose": pose.to_dict() if pose else None,
                    "scan_points": int(scan.points_xyz.shape[0]) if scan else 0,
                    "rgb_shape": list(rgb.shape) if rgb is not None else None,
                },
                indent=2,
            )
        )
    finally:
        adapter.close()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="recontwin",
        description="ReconTwin 3D: autonomous 3D voxel mapping & volumetric change detection",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_demo = sub.add_parser("demo-offline", help="Run full offline synthetic baseline vs patrol demo")
    p_demo.add_argument("--out", default="outputs/demo_offline")
    p_demo.add_argument("--fixtures", default=str(_DEFAULT_FIXTURE_DIR))
    p_demo.add_argument("--voxel-size", type=float, default=0.08)
    p_demo.add_argument("--threshold", type=float, default=0.20)
    p_demo.add_argument("--cluster-eps", type=float, default=0.35)
    p_demo.add_argument("--min-points", type=int, default=12)
    p_demo.add_argument("--min-z", type=float, default=0.12)
    p_demo.add_argument("--vlm", action="store_true", help="Enable optional VLM captioner if key set")
    p_demo.add_argument("--live-viewer", action="store_true", help="Open local Open3D viewer (laptop only)")
    p_demo.set_defaults(func=_cmd_demo_offline)

    p_diff = sub.add_parser("diff", help="Diff two PLY point clouds")
    p_diff.add_argument("--baseline", required=True)
    p_diff.add_argument("--patrol", required=True)
    p_diff.add_argument("--out", default="outputs/diff")
    p_diff.add_argument("--threshold", type=float, default=0.20)
    p_diff.add_argument("--cluster-eps", type=float, default=0.35)
    p_diff.add_argument("--min-points", type=int, default=12)
    p_diff.add_argument("--min-z", type=float, default=0.12)
    p_diff.add_argument("--sensor-origin", default=None, help="Optional world sensor origin 'x,y,z' for occlusion suppression")
    p_diff.set_defaults(func=_cmd_diff)

    p_probe = sub.add_parser("probe", help="Run a short live Cyberwave sensor probe (local laptop)")
    p_probe.add_argument("--env-id", default=None)
    p_probe.add_argument("--twin-uuid", default=None)
    p_probe.add_argument("--robot", default="unitree/go2")
    p_probe.add_argument("--mode", default="simulation")
    p_probe.add_argument("--max-duration", type=int, default=180)
    p_probe.set_defaults(func=_cmd_probe)

    p_scan = sub.add_parser("scan", help="Capture a live Cyberwave voxel map PLY (local laptop)")
    p_scan.add_argument("--env-id", default=None)
    p_scan.add_argument("--twin-uuid", default=None)
    p_scan.add_argument("--robot", default="unitree/go2")
    p_scan.add_argument("--mode", default="simulation")
    p_scan.add_argument("--max-duration", type=int, default=300)
    p_scan.add_argument("--capture-seconds", type=float, default=20.0)
    p_scan.add_argument("--voxel-size", type=float, default=0.08)
    p_scan.add_argument("--out", default="outputs/live_scan.ply")
    p_scan.set_defaults(func=_cmd_live_scan)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())

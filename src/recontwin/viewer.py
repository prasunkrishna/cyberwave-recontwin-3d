"""Optional interactive Open3D desktop viewer (local Windows laptop only)."""

from __future__ import annotations

import numpy as np

from recontwin.models import AnomalyCluster


def launch_open3d_viewer(
    baseline_pts: np.ndarray,
    added_pts: np.ndarray,
    removed_pts: np.ndarray,
    clusters: list[AnomalyCluster],
    window_name: str = "ReconTwin 3D — Live Diff Viewer",
) -> None:
    """Open an interactive Open3D window. Lazily imports open3d only when invoked."""
    try:
        import open3d as o3d
    except ImportError as exc:
        raise RuntimeError(
            "Open3D is not installed. On your local desktop, run: pip install -e '.[viewer]'"
        ) from exc

    geometries = []

    def _pcd(pts: np.ndarray, rgb: tuple[float, float, float]) -> object | None:
        if pts is None or pts.size == 0:
            return None
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
        cloud.paint_uniform_color(rgb)
        return cloud

    for cloud in (
        _pcd(baseline_pts, (0.13, 0.83, 0.93)),
        _pcd(added_pts, (0.94, 0.27, 0.27)),
        _pcd(removed_pts, (0.98, 0.80, 0.08)),
    ):
        if cloud is not None:
            geometries.append(cloud)

    for c in clusters:
        bbox = o3d.geometry.AxisAlignedBoundingBox(min_bound=c.bbox_min, max_bound=c.bbox_max)
        bbox.color = (0.94, 0.27, 0.27) if c.change_type == "added" else (0.98, 0.80, 0.08)
        geometries.append(bbox)

    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.6)
    geometries.append(frame)

    o3d.visualization.draw_geometries(geometries, window_name=window_name, width=1280, height=720)

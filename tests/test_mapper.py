from pathlib import Path

import numpy as np

from recontwin.geometry import read_ply
from recontwin.mapper import VoxelMap3D
from recontwin.models import Pose3D, ScanPacket


def test_voxel_compression_and_exact_centroid() -> None:
    vmap = VoxelMap3D(voxel_size=0.10)
    # 4 points inside same voxel [0.0..0.1)^3
    cluster_a = np.array(
        [
            [0.02, 0.02, 0.02],
            [0.08, 0.02, 0.02],
            [0.02, 0.08, 0.02],
            [0.08, 0.08, 0.02],
        ],
        dtype=np.float32,
    )
    # 1 point in another voxel
    cluster_b = np.array([[1.05, 2.05, 0.55]], dtype=np.float32)
    vmap.add_points(np.vstack([cluster_a, cluster_b]))

    assert vmap.raw_points == 5
    assert vmap.voxel_count == 2
    assert np.isclose(vmap.compression_ratio, 2.5)
    pts = vmap.to_array()
    assert np.allclose(pts[0], [0.05, 0.05, 0.02], atol=1e-5)
    assert np.allclose(pts[1], [1.05, 2.05, 0.55], atol=1e-5)


def test_voxel_map_transform_and_cap(tmp_path: Path) -> None:
    vmap = VoxelMap3D(voxel_size=0.10, max_voxels=2)
    scan = ScanPacket(
        points_xyz=np.array(
            [
                [1.0, 0.0, 0.5],
                [1.0, 0.0, 0.51],
                [2.0, 0.0, 0.5],
                [3.0, 0.0, 0.5],
                [np.nan, 0.0, 0.0],
            ],
            dtype=np.float32,
        ),
        pose=Pose3D(position=(0.5, 0.0, 0.2), orientation_xyzw=(0.0, 0.0, 0.0, 1.0), timestamp=1.0),
        seq=1,
        timestamp=1.0,
        sensor_offset_xyz=(0.0, 0.0, -0.15),
    )
    added = vmap.add_scan(scan)
    assert added == 4
    assert vmap.nan_or_range_dropped == 1
    assert vmap.voxel_count == 2
    assert vmap.capped_dropped == 1
    assert vmap.coverage_area_m2(cell_size=0.10) > 0.0

    ply_path = tmp_path / "map.ply"
    vmap.save_ply(ply_path, colors=(34, 211, 238))
    loaded, cols = read_ply(ply_path)
    assert loaded.shape == (2, 3)
    assert cols is not None and cols.shape == (2, 3)

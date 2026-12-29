from pathlib import Path

import numpy as np
import pytest

from recontwin.geometry import (
    clip_floor,
    compose_se3,
    compute_cloud_hash,
    pose_to_se3,
    quat_xyzw_to_matrix,
    read_ply,
    sanitize_points,
    transform_points,
    write_ply,
    yaw_to_quat_xyzw,
)


def test_quat_and_se3_transform() -> None:
    q90 = yaw_to_quat_xyzw(np.pi / 2.0)
    rot = quat_xyzw_to_matrix(q90)
    assert np.allclose(rot @ rot.T, np.eye(3), atol=1e-6)
    assert np.isclose(np.linalg.det(rot), 1.0, atol=1e-6)

    t_world_base = pose_to_se3((2.0, 3.0, 0.4), q90)
    t_base_sensor = pose_to_se3((0.0, 0.0, -0.15), (0.0, 0.0, 0.0, 1.0))
    t_ws = compose_se3(t_world_base, t_base_sensor)

    pts = np.array([[1.0, 0.0, 0.0]], dtype=np.float32)
    world = transform_points(pts, t_ws)
    assert np.allclose(world[0], [2.0, 4.0, 0.25], atol=1e-5)


def test_zero_quaternion_raises() -> None:
    with pytest.raises(ValueError):
        quat_xyzw_to_matrix((0.0, 0.0, 0.0, 0.0))


def test_sanitize_points_strips_nan_inf_and_range() -> None:
    raw = np.array(
        [
            [1.0, 0.0, 0.0],  # valid (1.0 m)
            [np.nan, 0.0, 0.0],  # nan
            [np.inf, 1.0, 0.0],  # inf
            [0.01, 0.0, 0.0],  # too close (<0.05)
            [40.0, 0.0, 0.0],  # too far (>30.0)
            [0.0, 2.0, 0.5],  # valid
        ],
        dtype=np.float32,
    )
    clean, dropped = sanitize_points(raw, min_range=0.05, max_range=30.0)
    assert dropped == 4
    assert clean.shape == (2, 3)
    assert np.all(np.isfinite(clean))

    empty, dropped_none = sanitize_points(None)
    assert empty.shape == (0, 3)
    assert dropped_none == 0


def test_clip_floor_and_hash_stability() -> None:
    pts = np.array([[0.0, 0.0, 0.02], [0.0, 0.0, 0.25], [1.0, 1.0, 5.0]], dtype=np.float32)
    clipped = clip_floor(pts, min_z=0.12, max_z=4.0)
    assert clipped.shape == (1, 3)
    assert np.isclose(clipped[0, 2], 0.25)

    h1 = compute_cloud_hash(clipped)
    h2 = compute_cloud_hash(clipped + 1e-5)
    h3 = compute_cloud_hash(clipped + 0.1)
    assert h1 == h2
    assert h1 != h3


@pytest.mark.parametrize("binary", [False, True])
def test_ply_round_trip(tmp_path: Path, binary: bool) -> None:
    pts = np.array([[1.25, -2.5, 0.75], [3.0, 4.0, 1.5]], dtype=np.float32)
    cols = np.array([[34, 211, 238], [239, 68, 68]], dtype=np.uint8)
    out = tmp_path / f"cloud_{'bin' if binary else 'asc'}.ply"
    write_ply(out, pts, colors=cols, binary=binary)

    loaded_pts, loaded_cols = read_ply(out)
    assert np.allclose(loaded_pts, pts, atol=1e-5)
    assert loaded_cols is not None
    assert np.array_equal(loaded_cols, cols)

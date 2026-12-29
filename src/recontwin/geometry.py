"""Pure NumPy 3D geometry utilities, point sanitization, and Open3D-free PLY I/O."""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Iterable

import numpy as np

# Verified from Phase 0 probe of unitree/go2 lidar_4d (radar link offset)
GO2_LIDAR_OFFSET_XYZ: tuple[float, float, float] = (0.0, 0.0, -0.15)
GO2_LIDAR_OFFSET_XYZW: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


def quat_xyzw_to_matrix(quat_xyzw: Iterable[float]) -> np.ndarray:
    """Convert a quaternion (x, y, z, w) into a 3x3 rotation matrix."""
    q = np.asarray(list(quat_xyzw), dtype=np.float64)
    if q.shape != (4,):
        raise ValueError(f"Expected quaternion with shape (4,), got {q.shape}")
    norm = float(np.linalg.norm(q))
    if norm <= 1e-12 or not np.isfinite(norm):
        raise ValueError("Quaternion must be finite and non-zero")
    x, y, z, w = q / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def yaw_to_quat_xyzw(yaw_rad: float) -> tuple[float, float, float, float]:
    """Create a Z-axis rotation quaternion in (x, y, z, w) order."""
    half = 0.5 * float(yaw_rad)
    return (0.0, 0.0, float(np.sin(half)), float(np.cos(half)))


def pose_to_se3(
    position: Iterable[float],
    orientation_xyzw: Iterable[float] = (0.0, 0.0, 0.0, 1.0),
) -> np.ndarray:
    """Build a 4x4 homogeneous SE(3) transform matrix from position and quaternion."""
    pos = np.asarray(list(position), dtype=np.float64)
    if pos.shape != (3,) or not np.all(np.isfinite(pos)):
        raise ValueError(f"Expected finite 3D position, got {pos!r}")
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = quat_xyzw_to_matrix(orientation_xyzw)
    t[:3, 3] = pos
    return t


def compose_se3(t_world_base: np.ndarray, t_base_sensor: np.ndarray) -> np.ndarray:
    """Compose two 4x4 SE(3) transforms: T_world_sensor = T_world_base @ T_base_sensor."""
    return np.asarray(t_world_base, dtype=np.float64) @ np.asarray(t_base_sensor, dtype=np.float64)


def transform_points(points: np.ndarray, se3: np.ndarray) -> np.ndarray:
    """Apply a 4x4 SE(3) transform to an (N, 3) point cloud and return float32."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"Expected points shape (N, 3), got {pts.shape}")
    mat = np.asarray(se3, dtype=np.float64)
    if mat.shape != (4, 4):
        raise ValueError(f"Expected SE(3) shape (4, 4), got {mat.shape}")
    out = pts @ mat[:3, :3].T + mat[:3, 3]
    return out.astype(np.float32)


def sanitize_points(
    points: np.ndarray | None,
    min_range: float = 0.05,
    max_range: float = 30.0,
) -> tuple[np.ndarray, int]:
    """Strip NaN/Inf and out-of-range returns, returning (clean_xyz_f32, dropped_count)."""
    if points is None:
        return np.empty((0, 3), dtype=np.float32), 0

    arr = np.asarray(points, dtype=np.float32)
    if arr.size == 0:
        return np.empty((0, 3), dtype=np.float32), 0
    if arr.ndim != 2 or arr.shape[1] < 3:
        raise ValueError(f"Expected point cloud with shape (N, >=3), got {arr.shape}")

    xyz = arr[:, :3]
    total = int(xyz.shape[0])
    finite_mask = np.all(np.isfinite(xyz), axis=1)
    clean = xyz[finite_mask]
    if clean.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32), total

    # Use float64 norm calculation to avoid overflow on extreme float32 inputs
    ranges = np.linalg.norm(clean.astype(np.float64), axis=1)
    range_mask = (ranges >= float(min_range)) & (ranges <= float(max_range))
    filtered = clean[range_mask]
    dropped = total - int(filtered.shape[0])
    return np.ascontiguousarray(filtered, dtype=np.float32), dropped


def clip_floor(points: np.ndarray, min_z: float = 0.12, max_z: float | None = None) -> np.ndarray:
    """Filter points to keep heights >= min_z (and <= max_z if provided)."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    mask = pts[:, 2] >= float(min_z)
    if max_z is not None:
        mask &= pts[:, 2] <= float(max_z)
    return np.ascontiguousarray(pts[mask], dtype=np.float32)


def compute_cloud_hash(points: np.ndarray | None) -> str:
    """Compute a deterministic BLAKE2b digest of a point cloud for duplicate detection."""
    if points is None or np.asarray(points).size == 0:
        return "empty"
    arr = np.ascontiguousarray(np.asarray(points, dtype=np.float32)[:, :3])
    quantized = np.round(arr, decimals=3)
    h = hashlib.blake2b(digest_size=16)
    h.update(str(quantized.shape).encode("ascii"))
    h.update(quantized.tobytes())
    return h.hexdigest()


def write_ply(
    path: str | Path,
    points: np.ndarray,
    colors: np.ndarray | tuple[int, int, int] | None = None,
    binary: bool = False,
) -> Path:
    """Write an (N, 3) point cloud to a standard PLY file without Open3D."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        pts = np.empty((0, 3), dtype=np.float32)
    elif pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"Expected points shape (N, 3), got {pts.shape}")

    n = int(pts.shape[0])
    rgb: np.ndarray | None = None
    if colors is not None:
        col_arr = np.asarray(colors)
        if col_arr.shape == (3,):
            rgb = np.broadcast_to(col_arr.astype(np.uint8), (n, 3)).copy()
        elif col_arr.shape == (n, 3):
            if np.issubdtype(col_arr.dtype, np.floating) and col_arr.size > 0 and col_arr.max() <= 1.0:
                rgb = np.clip(np.round(col_arr * 255.0), 0, 255).astype(np.uint8)
            else:
                rgb = np.clip(col_arr, 0, 255).astype(np.uint8)
        else:
            raise ValueError(f"Colors must have shape (3,) or ({n}, 3), got {col_arr.shape}")

    fmt = "binary_little_endian 1.0" if binary else "ascii 1.0"
    header_lines = [
        "ply",
        f"format {fmt}",
        f"element vertex {n}",
        "property float x",
        "property float y",
        "property float z",
    ]
    if rgb is not None:
        header_lines.extend(
            [
                "property uchar red",
                "property uchar green",
                "property uchar blue",
            ]
        )
    header_lines.append("end_header\n")
    header_bytes = "\n".join(header_lines).encode("ascii")

    if binary:
        with out_path.open("wb") as f:
            f.write(header_bytes)
            if n > 0:
                if rgb is not None:
                    dtype = np.dtype(
                        [
                            ("x", "<f4"),
                            ("y", "<f4"),
                            ("z", "<f4"),
                            ("red", "u1"),
                            ("green", "u1"),
                            ("blue", "u1"),
                        ]
                    )
                    buf = np.empty(n, dtype=dtype)
                    buf["x"] = pts[:, 0]
                    buf["y"] = pts[:, 1]
                    buf["z"] = pts[:, 2]
                    buf["red"] = rgb[:, 0]
                    buf["green"] = rgb[:, 1]
                    buf["blue"] = rgb[:, 2]
                    buf.tofile(f)
                else:
                    np.ascontiguousarray(pts, dtype="<f4").tofile(f)
    else:
        with out_path.open("w", encoding="ascii", newline="\n") as f:
            f.write(header_bytes.decode("ascii"))
            if n > 0:
                if rgb is not None:
                    for p, c in zip(pts, rgb):
                        f.write(
                            f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {int(c[0])} {int(c[1])} {int(c[2])}\n"
                        )
                else:
                    for p in pts:
                        f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")

    return out_path


def read_ply(path: str | Path) -> tuple[np.ndarray, np.ndarray | None]:
    """Read an ASCII or binary_little_endian PLY point cloud without Open3D."""
    in_path = Path(path)
    raw = in_path.read_bytes()
    marker = b"end_header\n"
    idx = raw.find(marker)
    if idx == -1:
        marker = b"end_header\r\n"
        idx = raw.find(marker)
    if idx == -1:
        raise ValueError(f"Invalid PLY file (missing end_header): {in_path}")

    header_text = raw[:idx].decode("ascii")
    payload = raw[idx + len(marker) :]

    fmt = ""
    vertex_count = 0
    in_vertex = False
    properties: list[tuple[str, str]] = []
    for line in header_text.splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        if parts[0] == "format":
            fmt = " ".join(parts[1:])
        elif parts[0] == "element":
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                vertex_count = int(parts[2])
        elif parts[0] == "property" and in_vertex:
            properties.append((parts[1], parts[2]))

    if vertex_count == 0:
        has_rgb = any(name in {"red", "r"} for _, name in properties)
        return (
            np.empty((0, 3), dtype=np.float32),
            np.empty((0, 3), dtype=np.uint8) if has_rgb else None,
        )

    prop_names = [name for _, name in properties]
    ix, iy, iz = prop_names.index("x"), prop_names.index("y"), prop_names.index("z")
    color_names = ("red", "green", "blue") if "red" in prop_names else ("r", "g", "b")
    has_color = all(name in prop_names for name in color_names)

    type_map = {
        "float": "<f4",
        "float32": "<f4",
        "double": "<f8",
        "float64": "<f8",
        "uchar": "u1",
        "uint8": "u1",
        "char": "i1",
        "int8": "i1",
        "ushort": "<u2",
        "uint16": "<u2",
        "short": "<i2",
        "int16": "<i2",
        "uint": "<u4",
        "uint32": "<u4",
        "int": "<i4",
        "int32": "<i4",
    }

    if fmt.startswith("ascii"):
        text = payload.decode("ascii").strip()
        if not text:
            return np.empty((0, 3), dtype=np.float32), None
        data = np.loadtxt(text.splitlines(), dtype=np.float64, ndmin=2)
        if data.shape[0] != vertex_count:
            raise ValueError(f"PLY vertex count mismatch: header={vertex_count}, got={data.shape[0]}")
        pts = data[:, [ix, iy, iz]].astype(np.float32)
        cols = None
        if has_color:
            ci = [prop_names.index(n) for n in color_names]
            cols = np.clip(np.round(data[:, ci]), 0, 255).astype(np.uint8)
        return np.ascontiguousarray(pts), cols

    if fmt.startswith("binary_little_endian"):
        dtype = np.dtype([(name, type_map[ptype]) for ptype, name in properties])
        arr = np.frombuffer(payload, dtype=dtype, count=vertex_count)
        pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
        cols = None
        if has_color:
            cols = np.column_stack([arr[n] for n in color_names]).astype(np.uint8)
        return np.ascontiguousarray(pts), cols

    raise ValueError(f"Unsupported PLY format: {fmt}")

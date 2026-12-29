"""Deterministic geometric anomaly labeling, Pillow evidence annotation, and optional VLM hook."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Protocol

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from recontwin.models import AnomalyCluster

_SEVERITY_COLORS: dict[str, tuple[int, int, int]] = {
    "critical": (239, 68, 68),
    "warning": (245, 158, 11),
    "info": (56, 189, 248),
}


class VLMBackend(Protocol):
    def caption(self, image_path: Path, cluster: AnomalyCluster) -> str | None: ...


class OptionalVLMClassifier:
    """Off-by-default pluggable VLM captioner with safe fallback."""

    def __init__(self, enabled: bool = False, timeout_s: float = 8.0) -> None:
        self.enabled = bool(enabled)
        self.timeout_s = float(timeout_s)

    def has_api_key(self) -> bool:
        return bool(os.environ.get("GEMINI_API_KEY") or os.environ.get("OPENAI_API_KEY"))

    def classify(self, cluster: AnomalyCluster, image_path: Path | None = None) -> str:
        base_label = classify_geometry(cluster)
        if not self.enabled or image_path is None or not self.has_api_key():
            return base_label
        # Live VLM HTTP calls are intentionally gated behind explicit opt-in flags.
        # Until a specific provider endpoint is enabled, fall back deterministically.
        return base_label


def classify_geometry(cluster: AnomalyCluster) -> str:
    """Derive a deterministic human-readable label from 3D cluster geometry."""
    dx, dy, dz = cluster.size_m
    footprint = max(dx, dy)
    if cluster.change_type == "added":
        if dz >= 1.2 and footprint <= 0.7:
            return "added_tall_obstruction"
        if cluster.volume_m3 >= 0.35 and footprint >= 0.7:
            return "added_aisle_blockage"
        if cluster.volume_m3 >= 0.08:
            return "added_obstacle_box"
        return "added_debris_cluster"

    if footprint >= 0.8 and dz <= 0.45:
        return "removed_pallet"
    if cluster.volume_m3 >= 0.15:
        return "removed_object"
    return "removed_item_cluster"


def _load_font(size: int = 16) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype("DejaVuSansMono.ttf", size)
    except Exception:
        return ImageFont.load_default()


def _make_placeholder_frame(width: int = 640, height: int = 360) -> Image.Image:
    img = Image.new("RGB", (width, height), (15, 23, 42))
    draw = ImageDraw.Draw(img)
    for x in range(0, width, 40):
        draw.line([(x, 0), (x, height)], fill=(30, 41, 59), width=1)
    for y in range(0, height, 40):
        draw.line([(0, y), (width, y)], fill=(30, 41, 59), width=1)
    font = _load_font(15)
    draw.text((20, height - 34), "SYNTHETIC EVIDENCE VIEW (NO LIVE RGB)", fill=(148, 163, 184), font=font)
    return img


def annotate_evidence_image(
    rgb_frame: np.ndarray | Image.Image | Path | str | None,
    cluster: AnomalyCluster,
    out_path: str | Path,
) -> Path:
    """Overlay anomaly telemetry banner and crosshair reticle onto an evidence frame."""
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)

    if rgb_frame is None:
        img = _make_placeholder_frame()
    elif isinstance(rgb_frame, (str, Path)):
        src = Path(rgb_frame)
        img = Image.open(src).convert("RGB") if src.exists() else _make_placeholder_frame()
    elif isinstance(rgb_frame, Image.Image):
        img = rgb_frame.convert("RGB").copy()
    else:
        arr = np.asarray(rgb_frame)
        if arr.ndim != 3 or arr.shape[2] < 3:
            img = _make_placeholder_frame()
        else:
            if arr.dtype != np.uint8:
                arr = np.clip(arr, 0, 255).astype(np.uint8)
            img = Image.fromarray(arr[:, :, :3], mode="RGB")

    w, h = img.size
    draw = ImageDraw.Draw(img, "RGBA")
    accent = _SEVERITY_COLORS.get(cluster.severity, (239, 68, 68))

    # Top telemetry strip
    banner_h = max(48, int(h * 0.14))
    draw.rectangle([(0, 0), (w, banner_h)], fill=(9, 14, 26, 220))
    draw.rectangle([(0, banner_h - 3), (w, banner_h)], fill=(*accent, 255))

    font_title = _load_font(max(13, min(20, int(h * 0.042))))
    font_meta = _load_font(max(11, min(16, int(h * 0.032))))

    title = f"{cluster.id} | {cluster.change_type.upper()} | {cluster.label} [{cluster.severity.upper()}]"
    cx, cy, cz = cluster.centroid
    sx, sy, sz = cluster.size_m
    meta = (
        f"pos=({cx:.2f}, {cy:.2f}, {cz:.2f})m  "
        f"size=({sx:.2f}x{sy:.2f}x{sz:.2f})m  "
        f"vol={cluster.volume_m3:.3f}m3  pts={cluster.point_count}"
    )
    draw.text((12, 6), title, fill=(248, 250, 252, 255), font=font_title)
    draw.text((12, banner_h // 2 + 2), meta, fill=(203, 213, 225, 255), font=font_meta)

    # Center target frame cue
    pad_x = int(w * 0.24)
    pad_top = banner_h + int((h - banner_h) * 0.18)
    pad_bot = h - int((h - banner_h) * 0.16)
    corner = max(16, int(min(w, h) * 0.06))
    x0, y0, x1, y1 = pad_x, pad_top, w - pad_x, pad_bot
    col = (*accent, 235)
    for px, py, dx, dy in (
        (x0, y0, corner, corner),
        (x1, y0, -corner, corner),
        (x0, y1, corner, -corner),
        (x1, y1, -corner, -corner),
    ):
        draw.line([(px, py), (px + dx, py)], fill=col, width=3)
        draw.line([(px, py), (px, py + dy)], fill=col, width=3)

    img.save(target, format="PNG")
    return target

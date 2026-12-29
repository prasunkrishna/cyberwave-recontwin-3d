"""Static PNG overview and self-contained interactive HTML 3D mission report generator."""

from __future__ import annotations

import base64
import html
import json
from pathlib import Path
from typing import Mapping

import numpy as np

from recontwin.models import AnomalyCluster, MissionMetrics


def _downsample_for_display(points: np.ndarray, max_points: int) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if pts.shape[0] <= max_points:
        return pts
    # Deterministic uniform stride keeps spatial coverage balanced without RNG jitter
    idx = np.linspace(0, pts.shape[0] - 1, num=max_points, dtype=np.int64)
    return pts[idx]


def _encode_image_data_uri(path: str | Path | None) -> str | None:
    if path is None:
        return None
    p = Path(path)
    if not p.exists():
        return None
    suffix = p.suffix.lower().lstrip(".")
    mime = "image/jpeg" if suffix in {"jpg", "jpeg"} else "image/png"
    b64 = base64.b64encode(p.read_bytes()).decode("ascii")
    return f"data:{mime};base64,{b64}"


def generate_overview_png(
    baseline_pts: np.ndarray,
    patrol_pts: np.ndarray,
    added_pts: np.ndarray,
    removed_pts: np.ndarray,
    clusters: list[AnomalyCluster],
    metrics: MissionMetrics,
    out_path: str | Path,
    occluded_pts: np.ndarray | None = None,
) -> Path:
    """Render a headless 2-panel Top-Down (XY) and Side Elevation (XZ) PNG overview."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.patches as patches
    import matplotlib.pyplot as plt

    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)

    fig, (ax_xy, ax_xz) = plt.subplots(1, 2, figsize=(14, 6.4), facecolor="#0b1120")
    fig.subplots_adjust(wspace=0.18, top=0.80, bottom=0.12, left=0.06, right=0.98)

    for ax in (ax_xy, ax_xz):
        ax.set_facecolor("#0f172a")
        ax.grid(True, color="#1e293b", linewidth=0.6, alpha=0.8)
        ax.tick_params(colors="#94a3b8", labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#334155")

    base_disp = _downsample_for_display(baseline_pts, 12_000)
    patrol_disp = _downsample_for_display(patrol_pts, 12_000)
    added_disp = _downsample_for_display(added_pts, 6_000)
    removed_disp = _downsample_for_display(removed_pts, 6_000)
    occ_disp = _downsample_for_display(occluded_pts, 4_000) if occluded_pts is not None else np.empty((0, 3), dtype=np.float32)

    if base_disp.shape[0] > 0:
        ax_xy.scatter(base_disp[:, 0], base_disp[:, 1], s=3, c="#22d3ee", alpha=0.55, label="Baseline")
        ax_xz.scatter(base_disp[:, 0], base_disp[:, 2], s=3, c="#22d3ee", alpha=0.55, label="Baseline")
    if patrol_disp.shape[0] > 0:
        ax_xy.scatter(patrol_disp[:, 0], patrol_disp[:, 1], s=1.5, c="#64748b", alpha=0.22, label="Patrol")
        ax_xz.scatter(patrol_disp[:, 0], patrol_disp[:, 2], s=1.5, c="#64748b", alpha=0.22, label="Patrol")
    if occ_disp.shape[0] > 0:
        ax_xy.scatter(occ_disp[:, 0], occ_disp[:, 1], s=8, c="#a78bfa", alpha=0.72, marker="x", linewidths=1.0, label="Occluded (shadow)")
        ax_xz.scatter(occ_disp[:, 0], occ_disp[:, 2], s=8, c="#a78bfa", alpha=0.72, marker="x", linewidths=1.0, label="Occluded (shadow)")
    if added_disp.shape[0] > 0:
        ax_xy.scatter(added_disp[:, 0], added_disp[:, 1], s=7, c="#ef4444", alpha=0.9, label="Added")
        ax_xz.scatter(added_disp[:, 0], added_disp[:, 2], s=7, c="#ef4444", alpha=0.9, label="Added")
    if removed_disp.shape[0] > 0:
        ax_xy.scatter(removed_disp[:, 0], removed_disp[:, 1], s=7, c="#facc15", alpha=0.9, label="Removed")
        ax_xz.scatter(removed_disp[:, 0], removed_disp[:, 2], s=7, c="#facc15", alpha=0.9, label="Removed")

    for c in clusters:
        col = "#ef4444" if c.change_type == "added" else "#facc15"
        bx0, by0, bz0 = c.bbox_min
        sx, sy, sz = c.size_m
        rect_xy = patches.Rectangle((bx0, by0), max(sx, 0.08), max(sy, 0.08), linewidth=1.8, edgecolor=col, facecolor="none")
        rect_xz = patches.Rectangle((bx0, bz0), max(sx, 0.08), max(sz, 0.08), linewidth=1.8, edgecolor=col, facecolor="none")
        ax_xy.add_patch(rect_xy)
        ax_xz.add_patch(rect_xz)
        lbl_bbox = {"boxstyle": "round,pad=0.22", "facecolor": "#0b1120", "edgecolor": col, "alpha": 0.90, "linewidth": 0.9}
        ax_xy.text(
            c.centroid[0],
            c.bbox_max[1] + 0.18,
            f"{c.id} ({c.change_type})",
            color=col,
            fontsize=8,
            ha="center",
            va="bottom",
            fontweight="bold",
            bbox=lbl_bbox,
        )
        ax_xz.text(
            c.centroid[0],
            c.bbox_max[2] + 0.12,
            c.id,
            color=col,
            fontsize=8,
            ha="center",
            va="bottom",
            fontweight="bold",
            bbox=lbl_bbox,
        )

    ax_xy.set_title("Top-Down Plan View (XY)", color="#f8fafc", fontsize=12, pad=12, fontweight="bold")
    ax_xy.set_xlabel("X (m)", color="#cbd5e1", fontsize=10)
    ax_xy.set_ylabel("Y (m)", color="#cbd5e1", fontsize=10)
    ax_xy.set_aspect("equal", adjustable="datalim")

    ax_xz.set_title("Side Elevation View (XZ)", color="#f8fafc", fontsize=12, pad=12, fontweight="bold")
    ax_xz.set_xlabel("X (m)", color="#cbd5e1", fontsize=10)
    ax_xz.set_ylabel("Z Height (m)", color="#cbd5e1", fontsize=10)

    # Ensure headroom above the highest anomaly label pill so nothing touches subplot titles
    if clusters:
        y_lo, y_hi = ax_xy.get_ylim()
        max_top_y = max(c.bbox_max[1] for c in clusters)
        ax_xy.set_ylim(y_lo, max(y_hi, max_top_y + max(0.55, (y_hi - y_lo) * 0.14)))
        z_lo, z_hi = ax_xz.get_ylim()
        max_top_z = max(c.bbox_max[2] for c in clusters)
        ax_xz.set_ylim(z_lo, max(z_hi, max_top_z + max(0.32, (z_hi - z_lo) * 0.14)))

    handles, labels = ax_xy.get_legend_handles_labels()
    if handles:
        leg = fig.legend(
            handles,
            labels,
            loc="upper right",
            bbox_to_anchor=(0.98, 0.96),
            ncol=len(handles),
            frameon=True,
            facecolor="#0f172a",
            edgecolor="#334155",
            labelcolor="#e2e8f0",
            fontsize=8.5,
        )
        for handle in leg.legend_handles:
            if hasattr(handle, "set_sizes"):
                handle.set_sizes([24])

    fig.suptitle(
        "ReconTwin 3D: Volumetric Change-Detection Overview",
        x=0.06,
        y=0.955,
        ha="left",
        color="#f8fafc",
        fontsize=15,
        fontweight="bold",
    )
    occ_text = f"  Occluded: {metrics.occluded_count}" if metrics.occluded_count > 0 else ""
    subtitle = (
        f"Robot: {metrics.robot_profile} ({metrics.runtime_mode})   |   "
        f"Raw: {metrics.raw_points:,} pts -> Voxels: {metrics.voxel_points:,} ({metrics.compression_ratio:.1f}x)   |   "
        f"Coverage: {metrics.coverage_m2:.1f} m2   |   "
        f"Added: {metrics.added_count}  Removed: {metrics.removed_count}{occ_text}  Stale Dropped: {metrics.stale_dropped}"
    )
    fig.text(0.06, 0.892, subtitle, color="#94a3b8", fontsize=9.5, ha="left")

    fig.savefig(target, dpi=140, facecolor=fig.get_facecolor())
    plt.close(fig)
    return target


def generate_html_report(
    baseline_pts: np.ndarray,
    patrol_pts: np.ndarray,
    added_pts: np.ndarray,
    removed_pts: np.ndarray,
    clusters: list[AnomalyCluster],
    metrics: MissionMetrics,
    out_path: str | Path,
    evidence_images: Mapping[str, str | Path] | None = None,
    occluded_pts: np.ndarray | None = None,
) -> Path:
    """Write a standalone, zero-CDN interactive HTML 3D mission report."""
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)

    base_disp = _downsample_for_display(baseline_pts, 6_500)
    patrol_disp = _downsample_for_display(patrol_pts, 4_500)
    added_disp = _downsample_for_display(added_pts, 4_000)
    removed_disp = _downsample_for_display(removed_pts, 4_000)
    occ_disp = _downsample_for_display(occluded_pts, 4_000) if occluded_pts is not None else np.empty((0, 3), dtype=np.float32)

    def _pack(arr: np.ndarray) -> list[list[float]]:
        if arr.size == 0:
            return []
        return [[round(float(r[0]), 3), round(float(r[1]), 3), round(float(r[2]), 3)] for r in arr]

    cluster_payload = []
    evidence_cards = []
    for c in clusters:
        entry = c.to_dict()
        ev_path = None
        if evidence_images and c.id in evidence_images:
            ev_path = evidence_images[c.id]
        elif c.evidence_image_path:
            ev_path = c.evidence_image_path
        uri = _encode_image_data_uri(ev_path)
        entry["evidence_data_uri"] = uri
        cluster_payload.append(entry)
        if uri:
            evidence_cards.append(
                f"""
                <div class="ev-card">
                  <img src="{uri}" alt="{html.escape(c.id)} evidence" />
                  <div class="ev-meta">
                    <span class="pill pill-{html.escape(c.severity)}">{html.escape(c.severity)}</span>
                    <strong>{html.escape(c.id)}</strong> · {html.escape(c.label)}
                  </div>
                </div>
                """
            )

    scene_data = {
        "baseline": _pack(base_disp),
        "patrol": _pack(patrol_disp),
        "added": _pack(added_disp),
        "removed": _pack(removed_disp),
        "occluded": _pack(occ_disp),
        "clusters": cluster_payload,
        "metrics": metrics.to_dict(),
    }
    scene_json = json.dumps(scene_data, separators=(",", ":"))

    rows_html = []
    for c in clusters:
        cx, cy, cz = c.centroid
        sx, sy, sz = c.size_m
        badge_cls = "tag-added" if c.change_type == "added" else "tag-removed"
        rows_html.append(
            f"""
            <tr data-id="{html.escape(c.id)}" onclick="focusCluster('{html.escape(c.id)}')">
              <td><strong>{html.escape(c.id)}</strong></td>
              <td><span class="tag {badge_cls}">{html.escape(c.change_type.upper())}</span></td>
              <td><span class="pill pill-{html.escape(c.severity)}">{html.escape(c.severity)}</span></td>
              <td>{html.escape(c.label)}</td>
              <td>({cx:.2f}, {cy:.2f}, {cz:.2f})</td>
              <td>{sx:.2f} × {sy:.2f} × {sz:.2f}</td>
              <td>{c.volume_m3:.3f}</td>
              <td>{c.point_count}</td>
            </tr>
            """
        )

    if not rows_html:
        rows_html.append(
            '<tr><td colspan="8" class="empty">No volumetric anomalies detected above threshold.</td></tr>'
        )

    evidence_section = (
        f'<section class="card"><h2>Evidence Frames</h2><div class="ev-grid">{"".join(evidence_cards)}</div></section>'
        if evidence_cards
        else ""
    )

    page = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>ReconTwin 3D: Mission Report</title>
  <style>
    :root {{
      --bg: #070d19;
      --panel: #0f172a;
      --border: #1e293b;
      --text: #e2e8f0;
      --muted: #94a3b8;
      --cyan: #22d3ee;
      --red: #ef4444;
      --yellow: #facc15;
      --amber: #f59e0b;
    }}
    * {{ box-sizing: border-box; }}
    body {{
      margin: 0; padding: 20px; background: var(--bg); color: var(--text);
      font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    }}
    header {{
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: baseline;
      gap: 12px; margin-bottom: 16px; padding-bottom: 12px; border-bottom: 1px solid var(--border);
    }}
    h1 {{ margin: 0; font-size: 22px; letter-spacing: -0.02em; }}
    h2 {{ margin: 0 0 12px 0; font-size: 15px; color: #f8fafc; }}
    .sub {{ color: var(--muted); font-size: 13px; }}
    .kpis {{
      display: grid; grid-template-columns: repeat(auto-fit, minmax(145px, 1fr));
      gap: 10px; margin-bottom: 16px;
    }}
    .kpi {{
      background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 12px 14px;
    }}
    .kpi .label {{ font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }}
    .kpi .val {{ font-size: 20px; font-weight: 700; margin-top: 4px; }}
    .val.added {{ color: var(--red); }}
    .val.removed {{ color: var(--yellow); }}
    .val.cyan {{ color: var(--cyan); }}
    .card {{
      background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
      padding: 14px; margin-bottom: 16px;
    }}
    .toolbar {{
      display: flex; flex-wrap: wrap; gap: 8px; align-items: center; justify-content: space-between;
      margin-bottom: 10px; font-size: 12px;
    }}
    .controls {{ display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }}
    button {{
      background: #17253d; color: var(--text); border: 1px solid #334155;
      border-radius: 6px; padding: 5px 10px; cursor: pointer; font-size: 12px;
    }}
    button:hover {{ border-color: var(--cyan); }}
    label.toggle {{
      display: inline-flex; align-items: center; gap: 5px; background: #111c30;
      border: 1px solid #26354d; border-radius: 6px; padding: 4px 8px; cursor: pointer;
    }}
    .swatch {{ width: 9px; height: 9px; border-radius: 50%; display: inline-block; }}
    #viewport {{
      width: 100%; height: 470px; display: block; border-radius: 8px;
      background: radial-gradient(circle at center, #111c33 0%, #060b16 100%);
      border: 1px solid var(--border); cursor: grab;
    }}
    #viewport:active {{ cursor: grabbing; }}
    .hint {{ color: var(--muted); font-size: 11px; margin-top: 6px; }}
    table {{ width: 100%; border-collapse: collapse; font-size: 13px; }}
    th, td {{ text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--border); }}
    th {{ color: var(--muted); font-size: 11px; text-transform: uppercase; letter-spacing: 0.04em; }}
    tbody tr {{ cursor: pointer; }}
    tbody tr:hover {{ background: #152238; }}
    .tag {{ font-size: 11px; font-weight: 700; padding: 2px 7px; border-radius: 99px; }}
    .tag-added {{ background: rgba(239,68,68,0.18); color: #fca5a5; border: 1px solid rgba(239,68,68,0.4); }}
    .tag-removed {{ background: rgba(250,204,21,0.16); color: #fde047; border: 1px solid rgba(250,204,21,0.4); }}
    .pill {{ font-size: 11px; font-weight: 600; padding: 2px 7px; border-radius: 6px; text-transform: uppercase; }}
    .pill-critical {{ background: rgba(239,68,68,0.22); color: #fca5a5; }}
    .pill-warning {{ background: rgba(245,158,11,0.22); color: #fcd34d; }}
    .pill-info {{ background: rgba(56,189,248,0.2); color: #7dd3fc; }}
    .empty {{ text-align: center; color: var(--muted); padding: 18px; }}
    .ev-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; }}
    .ev-card {{ border: 1px solid var(--border); border-radius: 8px; overflow: hidden; background: #09101f; }}
    .ev-card img {{ width: 100%; display: block; }}
    .ev-meta {{ padding: 8px 10px; font-size: 12px; color: #cbd5e1; }}
    footer {{ color: var(--muted); font-size: 11px; text-align: center; margin-top: 8px; }}
  </style>
</head>
<body>
  <header>
    <div>
      <h1>ReconTwin 3D: Mission Inspection Report</h1>
      <div class="sub">Autonomous 3D voxel reconstruction &amp; volumetric change detection on Cyberwave</div>
    </div>
    <div class="sub">
      Robot: <strong>{html.escape(metrics.robot_profile)}</strong> · Mode: <strong>{html.escape(metrics.runtime_mode)}</strong> ·
      Voxel: <strong>{metrics.voxel_size_m:.2f} m</strong> · Diff Threshold: <strong>{metrics.change_threshold_m:.2f} m</strong>
    </div>
  </header>

  <section class="kpis">
    <div class="kpi"><div class="label">Raw Points</div><div class="val">{metrics.raw_points:,}</div></div>
    <div class="kpi"><div class="label">Voxel Map</div><div class="val cyan">{metrics.voxel_points:,}</div></div>
    <div class="kpi"><div class="label">Compression</div><div class="val">{metrics.compression_ratio:.1f}×</div></div>
    <div class="kpi"><div class="label">Coverage</div><div class="val">{metrics.coverage_m2:.1f} m²</div></div>
    <div class="kpi"><div class="label">Added Anomalies</div><div class="val added">{metrics.added_count}</div></div>
    <div class="kpi"><div class="label">Removed Objects</div><div class="val removed">{metrics.removed_count}</div></div>
    <div class="kpi"><div class="label">Occluded Suppressed</div><div class="val" style="color:#a78bfa">{metrics.occluded_count}</div></div>
    <div class="kpi"><div class="label">Stale / Dup Dropped</div><div class="val">{metrics.stale_dropped + metrics.duplicate_dropped}</div></div>
  </section>

  <section class="card">
    <div class="toolbar">
      <div class="controls">
        <label class="toggle"><input type="checkbox" id="chk-base" checked /><span class="swatch" style="background:#22d3ee"></span>Baseline</label>
        <label class="toggle"><input type="checkbox" id="chk-patrol" checked /><span class="swatch" style="background:#64748b"></span>Patrol</label>
        <label class="toggle"><input type="checkbox" id="chk-added" checked /><span class="swatch" style="background:#ef4444"></span>Added</label>
        <label class="toggle"><input type="checkbox" id="chk-removed" checked /><span class="swatch" style="background:#facc15"></span>Removed</label>
        <label class="toggle"><input type="checkbox" id="chk-occluded" checked /><span class="swatch" style="background:#a78bfa"></span>Occluded</label>
        <label class="toggle"><input type="checkbox" id="chk-boxes" checked />3D Boxes</label>
      </div>
      <div class="controls">
        <button onclick="setPreset('iso')">Isometric</button>
        <button onclick="setPreset('top')">Top (XY)</button>
        <button onclick="setPreset('side')">Side (XZ)</button>
        <button onclick="resetView()">Reset</button>
      </div>
    </div>
    <canvas id="viewport"></canvas>
    <div class="hint">Drag to orbit · Scroll to zoom · Shift+Drag to pan · Click any anomaly row below to focus.</div>
  </section>

  <section class="card">
    <h2>Detected Volumetric Anomalies ({len(clusters)})</h2>
    <div style="overflow-x:auto">
      <table>
        <thead>
          <tr>
            <th>ID</th><th>Type</th><th>Severity</th><th>Label</th>
            <th>Centroid (m)</th><th>Size X×Y×Z (m)</th><th>Volume (m³)</th><th>Points</th>
          </tr>
        </thead>
        <tbody>{"".join(rows_html)}</tbody>
      </table>
    </div>
  </section>

  {evidence_section}

  <footer>Generated offline by ReconTwin 3D (pure NumPy + SciPy core, zero external CDN dependencies).</footer>

  <script>
    const DATA = {scene_json};
    const canvas = document.getElementById('viewport');
    const ctx = canvas.getContext('2d');

    const allPts = [...DATA.baseline, ...DATA.added, ...DATA.removed];
    let center = [0, 0, 0.8];
    let defaultDist = 14;
    if (allPts.length > 0) {{
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, minZ = Infinity, maxZ = -Infinity;
      for (const p of allPts) {{
        if (p[0] < minX) minX = p[0]; if (p[0] > maxX) maxX = p[0];
        if (p[1] < minY) minY = p[1]; if (p[1] > maxY) maxY = p[1];
        if (p[2] < minZ) minZ = p[2]; if (p[2] > maxZ) maxZ = p[2];
      }}
      center = [(minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5];
      defaultDist = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 4) * 1.45;
    }}

    const cam = {{
      target: [...center],
      yaw: -0.78,
      pitch: 0.58,
      dist: defaultDist,
    }};

    function resize() {{
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = Math.max(300, Math.floor(rect.width * dpr));
      canvas.height = Math.max(240, Math.floor(rect.height * dpr));
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      render();
    }}

    function project(pt, w, h) {{
      const x = pt[0] - cam.target[0];
      const y = pt[1] - cam.target[1];
      const z = pt[2] - cam.target[2];

      const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
      const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);

      // Rotate around Z (yaw), then around X (pitch) for Z-up robotics coordinates
      const rx = cy * x - sy * y;
      const ry = sy * x + cy * y;
      const depth = cp * ry + sp * z;
      const up = -sp * ry + cp * z;

      const zCam = cam.dist - depth;
      if (zCam <= 0.15) return null;
      const f = Math.min(w, h) * 0.92;
      return [w * 0.5 + (rx * f) / zCam, h * 0.5 - (up * f) / zCam, zCam];
    }}

    function drawPoints(pts, color, size, alpha, w, h) {{
      if (!pts || pts.length === 0) return;
      ctx.fillStyle = color;
      ctx.globalAlpha = alpha;
      for (let i = 0; i < pts.length; i++) {{
        const p = project(pts[i], w, h);
        if (!p) continue;
        const s = Math.max(1.2, Math.min(4.8, size * (10 / Math.max(p[2], 3))));
        ctx.fillRect(p[0] - s * 0.5, p[1] - s * 0.5, s, s);
      }}
      ctx.globalAlpha = 1.0;
    }}

    function drawBox(c, w, h) {{
      const [x0, y0, z0] = c.bbox_min;
      const [x1, y1, z1] = c.bbox_max;
      const corners = [
        [x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],
        [x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]
      ].map(pt => project(pt, w, h));
      if (corners.some(v => !v)) return;
      const edges = [
        [0,1],[1,2],[2,3],[3,0],
        [4,5],[5,6],[6,7],[7,4],
        [0,4],[1,5],[2,6],[3,7]
      ];
      const color = c.change_type === 'added' ? '#ef4444' : '#facc15';
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (const [a, b] of edges) {{
        ctx.moveTo(corners[a][0], corners[a][1]);
        ctx.lineTo(corners[b][0], corners[b][1]);
      }}
      ctx.stroke();

      const lbl = project([c.centroid[0], c.centroid[1], z1 + 0.18], w, h);
      if (lbl) {{
        ctx.font = 'bold 11px ui-monospace, SFMono-Regular, monospace';
        ctx.fillStyle = color;
        ctx.fillText(c.id + ' (' + c.change_type + ')', lbl[0] - 28, lbl[1]);
      }}
    }}

    function render() {{
      const rect = canvas.getBoundingClientRect();
      const w = rect.width, h = rect.height;
      ctx.clearRect(0, 0, w, h);

      // Floor reference grid at z=0
      ctx.strokeStyle = 'rgba(51, 65, 85, 0.35)';
      ctx.lineWidth = 1;
      for (let g = -10; g <= 10; g += 2) {{
        const a = project([g, -6, 0], w, h);
        const b = project([g, 6, 0], w, h);
        if (a && b) {{ ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }}
      }}
      for (let g = -6; g <= 6; g += 2) {{
        const a = project([-10, g, 0], w, h);
        const b = project([10, g, 0], w, h);
        if (a && b) {{ ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }}
      }}

      if (document.getElementById('chk-patrol').checked) drawPoints(DATA.patrol, '#64748b', 1.5, 0.32, w, h);
      if (document.getElementById('chk-base').checked) drawPoints(DATA.baseline, '#22d3ee', 2.0, 0.72, w, h);
      if (document.getElementById('chk-occluded').checked) drawPoints(DATA.occluded, '#a78bfa', 2.4, 0.72, w, h);
      if (document.getElementById('chk-added').checked) drawPoints(DATA.added, '#ef4444', 2.8, 0.96, w, h);
      if (document.getElementById('chk-removed').checked) drawPoints(DATA.removed, '#facc15', 2.8, 0.96, w, h);
      if (document.getElementById('chk-boxes').checked) {{
        for (const c of DATA.clusters) drawBox(c, w, h);
      }}
    }}

    function setPreset(name) {{
      if (name === 'top') {{ cam.yaw = 0.0; cam.pitch = 1.52; }}
      else if (name === 'side') {{ cam.yaw = 0.0; cam.pitch = 0.04; }}
      else {{ cam.yaw = -0.78; cam.pitch = 0.58; }}
      render();
    }}

    function resetView() {{
      cam.target = [...center];
      cam.dist = defaultDist;
      setPreset('iso');
    }}

    function focusCluster(id) {{
      const c = DATA.clusters.find(item => item.id === id);
      if (!c) return;
      cam.target = [...c.centroid];
      cam.dist = Math.max(4.0, Math.max(...c.size_m) * 4.2);
      render();
    }}

    let dragging = false, lastX = 0, lastY = 0, panning = false;
    canvas.addEventListener('pointerdown', e => {{
      dragging = true; panning = e.shiftKey || e.button === 2;
      lastX = e.clientX; lastY = e.clientY;
      canvas.setPointerCapture(e.pointerId);
    }});
    canvas.addEventListener('pointermove', e => {{
      if (!dragging) return;
      const dx = e.clientX - lastX, dy = e.clientY - lastY;
      lastX = e.clientX; lastY = e.clientY;
      if (panning) {{
        const scale = cam.dist * 0.0018;
        const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
        cam.target[0] -= cy * dx * scale;
        cam.target[1] += sy * dx * scale;
        cam.target[2] += dy * scale;
      }} else {{
        cam.yaw -= dx * 0.008;
        cam.pitch = Math.max(-0.35, Math.min(1.55, cam.pitch + dy * 0.008));
      }}
      render();
    }});
    canvas.addEventListener('pointerup', () => {{ dragging = false; }});
    canvas.addEventListener('contextmenu', e => e.preventDefault());
    canvas.addEventListener('wheel', e => {{
      e.preventDefault();
      cam.dist = Math.max(1.5, Math.min(80, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
      render();
    }}, {{ passive: false }});

    for (const id of ['chk-base', 'chk-patrol', 'chk-added', 'chk-removed', 'chk-occluded', 'chk-boxes']) {{
      document.getElementById(id).addEventListener('change', render);
    }}
    window.addEventListener('resize', resize);
    resize();
  </script>
</body>
</html>
"""
    target.write_text(page, encoding="utf-8")
    return target

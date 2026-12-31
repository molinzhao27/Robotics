"""JSON and concise Markdown reporting for HAND20 surface integrity audits."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .audit import SurfaceAuditResult


def render_markdown(results: list[SurfaceAuditResult], *, title: str = "HAND20 Surface Integrity Audit") -> str:
    lines: list[str] = [
        f"# {title}",
        "",
        "| Body | Status | Faces | Watertight | Winding | Volume (mm³) | Islands | Exact Crossings (Nonadj / SharedV) | Gross ≥0.02 / Fine | Max Depth (mm) | Near/Grazing | Folds | Degenerates | Time (s) |",
        "|---|---|---:|:---:|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in results:
        s = r.summary
        pose = (s.get("meta") or {}).get("pose")
        label = f"{r.identifier} ({pose})" if pose else r.identifier
        max_d = r.crossings.get("max_depth_mm", 0.0)
        lines.append(
            f"| `{label}` | **{r.status}** | {s['faces']:,} | "
            f"{'yes' if s['watertight'] else 'NO'} | "
            f"{'ok' if s['winding_consistent'] else 'FLIP'} | "
            f"{s['signed_volume_mm3']:,.1f} | {s['disconnected_islands']} | "
            f"**{s['exact_transverse_crossings']:,}** ({s['nonadjacent_crossings']:,}/{s['shared_vertex_crossings']:,}) | "
            f"{s['gross_self_intersections']:,} / {s['fine_self_intersections']:,} | "
            f"{max_d:.5f} | {s['near_contact_grazing_pairs']:,} | "
            f"{s['adjacent_sewing_folds']:,} | {s['degenerate_triangles']:,} | {r.duration_s:.2f} |"
        )
    lines.append("")

    failed = [r for r in results if r.failures]
    if failed:
        lines.append("## Actionable Failures & Crossing Hotspots")
        lines.append("")
        for r in failed:
            pose = (r.summary.get("meta") or {}).get("pose")
            label = f"{r.identifier} ({pose})" if pose else r.identifier
            lines.append(f"### `{label}` (`{r.source_path}`, sha256 `{r.sha256[:12]}`)")
            for fl in r.failures:
                lines.append(f"- **FAIL:** {fl}")
            for w in r.warnings:
                lines.append(f"- *WARN:* {w}")
            hotspots = r.crossings.get("hotspots", [])
            if hotspots:
                lines.append("- **Top Spatial Hotspots (5 mm cluster radius):**")
                for i, h in enumerate(hotspots[:8], 1):
                    lines.append(
                        f"  {i}. `{h['crossing_pairs']}` pairs, max depth `{h['max_depth_mm']:.5f} mm`, "
                        f"centroid `{h['centroid_xyz_mm']}`, worst faces `{h['worst_pair']}` at `{h['worst_xyz_mm']}`"
                    )
            lines.append("")

    lines.append("## Method & Conservative Uncertainty")
    lines.append("- Read-only audit on exported tessellated meshes; zero auto-repair.")
    lines.append(
        "- Exact transverse piercing (no depth cut-off for FAIL: plane depth > 1e-9 mm and strictly inside triangle > 1e-7 mm) "
        "covering both nonadjacent pairs (0 shared vertices, all 6 edges) and shared-vertex folds (1 shared vertex, 2 opposite edges). "
        "Shared-edge manifold pairs (>=2 shared vertices) are never flagged as transverse crossings; near-contact/grazing and coplanar pairs are classified separately."
    )
    return "\n".join(lines) + "\n"


def write_outputs(
    results: list[SurfaceAuditResult],
    out_dir: Path,
    *,
    title: str = "HAND20 Surface Integrity Audit",
    extra_meta: dict[str, Any] | None = None,
) -> dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    overall = (
        "FAIL"
        if any(r.status == "FAIL" for r in results)
        else ("WARN" if any(r.status == "WARN" for r in results) else "PASS")
    )
    payload = {
        "schema": "hand20.surface_integrity_batch.v1",
        "title": title,
        "overall_status": overall,
        "count": len(results),
        "failed_count": sum(1 for r in results if r.status == "FAIL"),
        "warn_count": sum(1 for r in results if r.status == "WARN"),
        "pass_count": sum(1 for r in results if r.status == "PASS"),
        "meta": extra_meta or {},
        "results": [r.to_dict() for r in results],
    }
    json_path = out_dir / "summary.json"
    md_path = out_dir / "summary.md"
    json_path.write_text(json.dumps(payload, indent=2) + "\n")
    md_path.write_text(render_markdown(results, title=title))
    return {"json": json_path, "md": md_path}

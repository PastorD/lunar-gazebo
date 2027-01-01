"""North-up DEM hillshade and a self-contained, selectable route overview."""

from __future__ import annotations

import base64
import io
import json
import math
from collections.abc import Mapping
from pathlib import Path
from string import Template
from typing import Any

import numpy as np
from PIL import Image

from .world import ElevationModel, Scene

PALETTE = ("#ffba61", "#6febf5", "#c5eb8b", "#d4b8ff", "#ff8e86", "#65b6ff")


def _encode(data: bytes) -> str:
    return base64.b64encode(data).decode()


def hillshade(dem: ElevationModel, bounds: tuple[float, ...], width: int, height: int) -> str:
    """Fixed NW cartographic illumination of the measured surface, north at top."""
    w, s, e, n = bounds
    x = np.linspace(w, e, width)
    y = np.linspace(n, s, height)
    z = np.vstack([dem(x[None, :], part[:, None]) for part in np.array_split(y, 8)])
    if not np.isfinite(z).all():
        raise ValueError("Survey map extends outside the DEM")
    south, east = np.gradient(z, (n - s) / (height - 1), (e - w) / (width - 1))
    # Unit normal (-east, south, 1) dotted with (-0.5, 0.5, sqrt(0.5)).
    intensity = (0.5 * (east + south) + math.sqrt(0.5)) / np.sqrt(1 + east**2 + south**2)
    lo, hi = np.percentile(intensity, [0.5, 99.5])
    level = np.clip(0.5 + (intensity - (lo + hi) / 2) / max(0.01, hi - lo), 0, 1)
    rgb = np.array([18, 25, 32]) + level[..., None] * np.array([120, 124, 126])
    buf = io.BytesIO()
    Image.fromarray(rgb.astype("uint8")).save(buf, format="PNG")
    return _encode(buf.getvalue())


def _scale(length: float) -> float:
    base = 10 ** math.floor(math.log10(length / 4))
    return max(a * base for a in (1, 2, 5) if a * base <= length / 4)


def _map(scene: Scene, meta: dict[str, Any], paths: Mapping[str, np.ndarray]) -> str:
    west, south, east, north = meta["config"]["area_m"]
    dx, dy = east - west, north - south
    scale = 1024 / max(dx, dy)
    w, h = dx * scale, dy * scale
    shade = hillshade(scene.dem, (west, south, east, north), max(16, round(w)), max(16, round(h)))
    spacing = _scale(max(dx, dy))
    svg = [
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
            f'viewBox="-62 -10 {w + 78} {h + 68}" role="img" aria-label="All traverses on DEM hillshade, north up" '
            'font-family="monospace" font-size="18" fill="#bbc9d4">'
        ),
        '<rect x="-100" y="-50" width="1300" height="1180" fill="#101a22"/>',
        f'<image width="{w}" height="{h}" preserveAspectRatio="none" xlink:href="data:image/png;base64,{shade}"/>',
    ]
    for tick in np.arange(math.ceil(west / spacing), math.floor(east / spacing) + 1) * spacing:
        x = (tick - west) * scale
        svg.append(
            f'<path d="M{x} 0V{h}" stroke="#fff" opacity=".19" stroke-dasharray="4 10"/>'
            f'<text x="{x}" y="{h + 28}" text-anchor="middle">{tick:g}</text>'
        )
    for tick in np.arange(math.ceil(south / spacing), math.floor(north / spacing) + 1) * spacing:
        y = (north - tick) * scale
        svg.append(
            f'<path d="M0 {y}H{w}" stroke="#fff" opacity=".19" stroke-dasharray="4 10"/>'
            f'<text x="-9" y="{y + 6}" text-anchor="end">{tick:g}</text>'
        )
    svg.append(f'<text x="{w / 2}" y="{h + 52}" text-anchor="middle">East (m)</text>')
    svg.append(
        '<g id="hazards" display="none" stroke="#f4e3bf" fill="none" opacity=".82" stroke-width="1.7">'
    )
    for kind in ("craters", "rocks"):
        for x, y, d in paths[kind]:
            if west < x < east and south < y < north:
                svg.append(
                    f'<circle cx="{(x - west) * scale:.1f}" cy="{(north - y) * scale:.1f}" '
                    f'r="{max(1.7, d / 2 * scale):.1f}" fill="{"#f4e3bf" if kind == "rocks" else "none"}"/>'
                )
    svg.append("</g>")
    for row in meta["routes"]:
        i = row["id"]
        c = PALETTE[(i - 1) % len(PALETTE)]
        x, y = (paths[f"x_{i}"] - west) * scale, (north - paths[f"y_{i}"]) * scale
        # The NPZ retains the full validated sampling. Simplify only the display.
        idx = np.unique(np.linspace(0, len(x) - 1, min(len(x), 560)).astype(int))
        points = " ".join(f"{x[k]:.2f},{y[k]:.2f}" for k in idx)
        angle = math.degrees(math.atan2(y[-1] - y[-2], x[-1] - x[-2]))
        svg.append(
            f'<g class="track" data-id="{i}" stroke-linejoin="round" fill="none">'
            f"<title>Route {i:02} · {row['horizontal_length_m']:.2f} m</title>"
            f'<path class="halo" stroke="#0a1119" opacity=".85" stroke-width="6.8" d="M{points}"/>'
            f'<path class="route" stroke="{c}" stroke-width="3.7" d="M{points}"/>'
            f'<g stroke="#0a1119" stroke-width="2.6" fill="{c}">'
            f'<circle cx="{x[0]}" cy="{y[0]}" r="6.2"/>'
            f'<path transform="translate({x[-1]} {y[-1]}) rotate({angle})" d="M3 0L-16 -8L-12 0L-16 8Z"/>'
            "</g></g>"
        )
    if min(w, h) > 250:
        size = spacing * scale
        svg.append(
            '<g fill="#fff" stroke="#121a20" stroke-width="4" paint-order="stroke">'
            f'<text x="{w - 34}" y="35" text-anchor="middle" font-weight="bold">N</text>'
            f'<path transform="translate({w - 34},45)" d="M0 0L10 36L0 29L-10 36Z"/>'
            f'<text x="{w - 26 - size / 2}" y="{h - 44}" text-anchor="middle">{spacing:g} m</text>'
            f'<path d="M{w - 26 - size},{h - 30}h{size}" stroke-width="9"/>'
            f'<path d="M{w - 26 - size},{h - 30}h{size}" stroke="#fff" stroke-width="5"/></g>'
        )
    svg.append("</svg>")
    return "".join(svg)


def report(out: Path, scene: Scene, meta: dict[str, Any]) -> None:
    """Write an interactive route report and a standalone SVG overview."""
    with np.load(out / "paths.npz") as paths:
        svg = _map(scene, meta, paths)
    (out / "overview.svg").write_text(svg)
    images = {
        row["id"]: _encode((out / f"route_{row['id']:03d}" / "camera.png").read_bytes())
        for row in meta["routes"]
        if "topic_counts" in row
    }
    template = Template(Path(__file__).with_name("survey.html").read_text())
    payload = json.dumps([meta, images, PALETTE], allow_nan=False).replace("<", r"\u003c")
    html = template.substitute(
        data=payload, map=svg, csv=_encode((out / "waypoints.csv").read_bytes())
    )
    (out / "report.html").write_text(html)

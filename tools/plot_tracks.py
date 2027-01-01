"""Draw the SCM track snapshot for the matched eastbound traverse.

Uses the rover's 2 cm SCM grid and DejaVu Sans (fonts-dejavu-core on Ubuntu).
"""

from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from PIL import Image, ImageDraw, ImageFont


def plot_tracks(path: Path, output: Path) -> None:
    """Plot permanent vertical depression at cell centres 2 ≤ x < 10 m."""
    rows = np.genfromtxt(path, names=True, delimiter=",", ndmin=1)
    strip = rows[(rows["x"] >= 2) & (rows["x"] < 10)]
    if not len(strip) or not np.all(np.isfinite(strip["depth"]) & (strip["depth"] > 0)):
        raise ValueError("Expected positive SCM depths in the 2–10 m strip")
    cells = np.stack((strip["x"], strip["y"])) / 0.02
    if not np.allclose(cells, np.rint(cells), atol=1e-6, rtol=0):
        raise ValueError("Expected world coordinates on a 2 cm grid")
    x, y = np.rint(cells).astype(int)
    half = max(70, int(abs(y).max()) + 8)
    depth = np.zeros((2 * half + 1, 400))
    depth[half - y, x - 100] = 1000 * strip["depth"]

    # A linear palette with a rounded upper bound. Keep the 2 cm cells square
    # and draw the registration grid only where the terrain is undisturbed.
    limit = 4 * int(np.ceil(np.max(depth) / 4))
    stops = np.array(
        [[19, 26, 37], [46, 79, 125], [41, 145, 153], [150, 203, 140], [255, 222, 125]]
    )

    def colors(values: NDArray[np.float64]) -> NDArray[np.uint8]:
        """Map wheel sinkage to the depth color scale."""
        channels = [np.interp(values, np.linspace(0, limit, len(stops)), c) for c in stops.T]
        return np.stack(channels, axis=-1).round().astype("uint8")

    pixels = colors(depth)
    j, i = np.indices(depth.shape)
    pixels[((i % 50 == 0) | ((j - half) % 50 == 0)) & (depth == 0)] = [42, 51, 62]
    left, top = 126, 128
    w, h = 4 * depth.shape[1], 4 * depth.shape[0]
    image = Image.new("RGB", (1800, top + h + 82), "#191e23")
    image.paste(Image.fromarray(pixels).resize((w, h), Image.Resampling.NEAREST), (left, top))
    draw = ImageDraw.Draw(image)
    regular = ImageFont.truetype("DejaVuSans.ttf", 28)
    bold = ImageFont.truetype("DejaVuSans-Bold.ttf", 36)

    def label(
        x: int,
        y: int,
        text: str,
        anchor: str = "mm",
        font: ImageFont.FreeTypeFont = regular,
        color: str = "#d2d7de",
    ) -> None:
        """Draw a text label at the requested anchor."""
        draw.text((x, y), text, fill=color, anchor=anchor, font=font)

    label(44, 44, "SCM   /   Permanent rut depth", "lm", bold, "#f3f1ec")
    label(44, 91, "North up   ·   2 cm grid   ·   Eastbound", "lm", color="#b3b9c1")
    bar = colors(np.linspace(0, limit, 640)[None, :])
    image.paste(Image.fromarray(bar).resize((640, 22)), (1086, 32))
    for k in range(5):
        label(1086 + k * 160, 86, f"{limit * k // 4}" + (" mm" if k == 4 else ""))
    for north in range(-(half // 50), half // 50 + 1):
        label(left - 20, top + 2 + 4 * (half - north * 50), f"{north} m", "rm")
    for east in range(2, 11):
        label(left + 2 + (east - 2) * 200, top + h + 38, f"{east} m")
    image.save(output, optimize=True)

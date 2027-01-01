"""Measure two ISRO NavCam foregrounds and the regolith shader diagnostic.

Run from the checkout with uv run --locked python -m tools.compare_pragyan. Downloads are
held in memory unless --cache is set. Credits and assumptions in docs/terrain.md.
"""

import argparse
import hashlib
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from PIL import Image

from lunar_sim.materials import contrast_check

FRAMES = {
    "crater.jpg": (
        "https://pbs.twimg.com/media/F4nOFc8bwAIhUFz?format=jpg&name=large",
        "eec75adecf684411c874b21ecd342dd3ea022a6f939210d70802ca522166baae",
    ),
    "tracks.jpg": (
        "https://mb.web.sapo.io/8038080f9d57fccbb0899cb096077c6f5e66162f.jpg",
        "b1ea871d0bfa9be9a5dfefdabb5491296ab8e346f84b117f7a886581094836c1",
    ),
}


def reference_metrics(filename: str, cache: Path | None = None) -> tuple[float, float]:
    """Measure relative contrast and horizontal variation in the verified foreground."""
    url, digest = FRAMES[filename]
    path = None if cache is None else Path(cache) / filename
    if path and path.is_file():
        data = path.read_bytes()
    else:
        with urlopen(url, timeout=30) as reply:
            data = reply.read(2_000_000)
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"{filename} changed. Check the source and crop before comparing.")
    if path and not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    # Area-average reference samples to a common 512-row analysis grid.
    # Measure undisturbed near ground to the left of the rover wheel tracks.
    with Image.open(BytesIO(data)) as frame:
        shape = (round(512 * frame.width / frame.height), 512)
        luma = frame.convert("L").resize(shape, Image.Resampling.BOX)
        roi = np.asarray(luma, dtype=float)[325:436, 35:197]
    return roi.std() / roi.mean(), np.abs(np.diff(roi, axis=1)).mean() / roi.mean()


def main() -> None:
    """Compare NavCam ground texture with the generated regolith swatch."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cache", type=Path, help="Reuse or store private JPEGs outside the checkout"
    )
    args = parser.parse_args()
    print("sample             CV    horizontal change / mean")
    for filename in FRAMES:
        cv, change = reference_metrics(filename, args.cache)
        print(f"{filename:16s} {cv:.4f}  {change:.4f}")
    cv, change = contrast_check()
    print(f"regolith swatch  {cv:.4f}  {change:.4f}")


if __name__ == "__main__":
    main()

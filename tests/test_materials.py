"""Regolith and rock texture generation, encoding and display contrast."""

from pathlib import Path

import numpy as np
from PIL import Image

from lunar_sim.materials import contrast_check, texture_arrays, write_materials


def test_normalized_periodic_materials() -> None:
    """Keep material channels in range and seamless across texture boundaries."""
    for name in ("regolith", "rock"):
        albedo, n, rough = texture_arrays(name, size=128)
        assert albedo.shape == n.shape == (128, 128, 3)
        assert rough.shape == (128, 128)
        np.testing.assert_allclose(np.linalg.norm(n, axis=2), 1.0)
        assert np.all(n[..., 2] > 0)
        assert np.all((0 < albedo) & (albedo < 1))
        assert np.all((0.6 <= rough) & (rough <= 1))
        # Wrapped pixels are adjacent samples, not duplicate end points.
        for arr in (albedo, n, rough):
            for axis in (0, 1):
                jump = np.abs(np.diff(arr, axis=axis))
                across = np.abs(np.take(arr, 0, axis=axis) - np.take(arr, -1, axis=axis))
                assert across.mean() < 2 * jump.mean()


def test_png_encoding(tmp_path: Path) -> None:
    """Verify image modes, dimensions and mean albedo after PNG encoding."""
    write_materials(tmp_path, size=64)
    assert len(list(tmp_path.glob("*.png"))) == 6
    for name in ("regolith", "rock"):
        for channel in ("albedo", "normal", "roughness"):
            with Image.open(tmp_path / f"{name}_{channel}.png") as im:
                assert im.size == (64, 64)
                assert im.mode == ("L" if channel == "roughness" else "RGB")
                if channel == "albedo":
                    assert 75 < np.array(im).mean() < 130


def test_display_contrast_regression() -> None:
    """Bound texture contrast and separation between material types."""
    cv, difference = contrast_check()
    assert 0.33 < cv < 0.38
    assert 0.16 < difference < 0.20

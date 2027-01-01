"""Periodic, light-independent Gazebo PBR textures and a contrast diagnostic."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import numpy as np
from PIL import Image


def _unit(a: np.ndarray) -> np.ndarray:
    return (a - a.mean()) / max(1e-12, a.std())


def _noise(rng: np.random.Generator, size: int) -> Callable[[float], np.ndarray]:
    """Gaussian random fields on a torus, with scale specified at 512 texels."""
    uv = np.fft.fftfreq(size) * (size / 512)
    freq2 = uv[:, None] ** 2 + uv[None, : size // 2 + 1] ** 2

    def band(sigma: float) -> np.ndarray:
        """Generate one periodic band of Gaussian-filtered noise."""
        p = np.fft.rfft2(rng.standard_normal((size, size)))
        p *= np.exp(-2 * np.pi**2 * sigma**2 * freq2)
        return _unit(np.fft.irfft2(p, s=(size, size), axes=(0, 1)))

    return band


def _normal(h: np.ndarray, slope: float) -> np.ndarray:
    # PNG image rows point down. Tangent-space +V points up the texture.
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * 0.5
    dy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * 0.5
    scale = slope / max(1e-10, np.sqrt(np.mean(dx * dx + dy * dy)))
    normals = np.stack([-scale * dx, scale * dy, np.ones_like(h)], axis=-1)
    return normals / np.linalg.norm(normals, axis=-1, keepdims=True)


def _srgb(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return np.where(x < 0.0031308, 12.92 * x, 1.055 * x ** (1 / 2.4) - 0.055)


def texture_arrays(
    material: str = "regolith", seed: int = 42, size: int = 512
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return linear RGB albedo, signed OpenGL tangent normals, and roughness."""
    if material not in ("regolith", "rock"):
        raise ValueError("material must be regolith or rock")
    if size < 32 or size > 4096:
        raise ValueError("choose a texture width between 32 and 4096")
    rng = np.random.default_rng([int(seed) % 2**64, int(material == "rock")])
    field = _noise(rng, size)
    tint = field(34)
    mid = field(9)
    aggregate = field(2.1)
    grain = field(1.08 if material == "regolith" else 0.67)
    grit = field(0.23)
    if material == "regolith":
        # Angular clumps and discrete pebble tips within the dust matrix.
        clasts = np.maximum(aggregate + 0.32 * grain - 1.4, 0)
        h = 2 * mid + aggregate + 0.42 * grain + 0.05 * grit + 1.6 * clasts
        value = 0.146 * (
            1 + 0.044 * tint + 0.038 * mid + 0.041 * grain + 0.042 * grit + 0.09 * clasts
        )
        albedo = value[..., None] * np.array([1.018, 1.0, 0.967])
        roughness = 0.92 + 0.017 * mid + 0.016 * grain - 0.04 * clasts
        normal = _normal(h, 0.18)
    else:
        fracture = np.exp(-(((field(27) + 0.17 * mid + 0.04 * aggregate) / 0.062) ** 2))
        pits = np.maximum(-grain - 0.55 * aggregate - 1.8, 0)
        h = 2.3 * mid + aggregate + 0.39 * grain + 0.16 * grit - 1.9 * fracture - 1.3 * pits
        value = 0.121 * (
            1
            + 0.11 * tint
            + 0.07 * mid
            + 0.08 * aggregate
            + 0.076 * grit
            - 0.21 * fracture
            - 0.23 * pits
        )
        albedo = value[..., None] * np.array([1.001, 1.0, 0.986])
        roughness = 0.81 + 0.046 * mid + 0.03 * grain + 0.07 * fracture
        normal = _normal(h, 0.24)
    return np.clip(albedo, 0.025, 0.32), normal, np.clip(roughness, 0.60, 0.995)


def write_materials(output_dir: Path, seed: int = 42, size: int = 512) -> None:
    """Write six PNGs for Gazebo's metal/roughness workflow, metalness = 0."""
    directory = Path(output_dir)
    directory.mkdir(exist_ok=True, parents=True)
    for name in ("regolith", "rock"):
        color, normal, roughness = texture_arrays(name, seed, size)
        for channel, values in (
            ("albedo", _srgb(color)),
            ("normal", 0.5 + 0.5 * normal),
            ("roughness", roughness),
        ):
            pixels = np.rint(255 * values).astype(np.uint8)
            Image.fromarray(pixels).save(directory / f"{name}_{channel}.png")


def contrast_check(seed: int = 42, elevation: float = 10.0) -> tuple[float, float]:
    """Display-space texture diagnostic only. This is not a camera model."""
    color, normal, _ = texture_arrays(seed=seed)
    e = np.deg2rad(elevation)
    irradiance = np.maximum(0, normal @ [np.cos(e), 0.0, np.sin(e)])
    # Fixed tone curve and black pedestal for comparison with published JPEGs.
    luma = (color.mean(axis=2) * (irradiance + 0.006)) ** (1 / 2.2)
    return float(luma.std() / luma.mean()), float(
        np.abs(np.diff(luma, axis=1)).mean() / luma.mean()
    )

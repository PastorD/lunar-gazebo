"""Radiance, reciprocity and parameter checks for lunar reflectance models."""

from math import cos, exp, log, pi, radians, sqrt

import numpy as np
import pytest

from lunar_sim.photometry import (
    MODELS,
    HapkeParameters,
    ShkuratovParameters,
    radiance_factor,
    shade,
)


@pytest.mark.parametrize("model", MODELS)
def test_direct_only_visibility_and_vector_directions(model: str) -> None:
    """Mask occluded and back-facing samples and scale lit radiance."""
    normals = np.array([[0, 0, 2], [0, 0, -1], [1, 0, 0], [0, 0, 0]])
    sun = [0, 0, 3]
    view = [0, 0, 1]
    result = shade(normals, sun, view, model, visibility=[0.25, 1, 1, 1], relative_albedo=1.5)
    normal = float(radiance_factor(1, 1, 0, model))
    assert normal > 0
    np.testing.assert_allclose(result, [0.375 * normal, 0, 0, 0])
    assert shade(view, sun, [0, 0, -1], model) == 0
    assert shade(view, sun, view, model, visibility=0) == 0
    assert shade(view, [0, 0, 0], view, model) == 0


@pytest.mark.parametrize("model", MODELS)
def test_broadcast_and_grazing(model: str) -> None:
    """Keep the full grid of low-angle illumination and views finite."""
    altitude = np.deg2rad([0.0001, 1, 15, 80, 90])
    x, z = np.cos(altitude), np.sin(altitude)
    sun = np.stack([x, x * 0, z], axis=-1)
    view = np.stack([-x, x * 0, z], axis=-1)
    with np.errstate(divide="raise", invalid="raise", over="raise"):
        image = shade([0, 0, 1], sun[:, None, :], view[None, :, :], model)
        assert image.shape == (5, 5)
        assert np.isfinite(image).all()
        assert (image >= 0).all()
        np.testing.assert_allclose(image[-1, -1], radiance_factor(1, 1, 0, model))


@pytest.mark.parametrize("model", ["hapke", "shkuratov", "lambert", "lommel_seeliger"])
def test_brdf_reciprocity(model: str) -> None:
    """Swap source and observer directions in reciprocal reflectance models."""
    # A reciprocal BRDF gives equal I/F divided by cos(incidence) when
    # exchanging light and camera. The two NAC regressions do not impose it.
    rng = np.random.default_rng(2026)
    u, v = rng.uniform(0.001, 1, size=(2, 1024))
    psi = rng.uniform(0, pi, size=u.shape)
    phase = np.arccos(u * v + np.sqrt((1 - u**2) * (1 - v**2)) * np.cos(psi))
    a = radiance_factor(u, v, phase, model) / u
    b = radiance_factor(v, u, phase, model) / v
    np.testing.assert_allclose(a, b, atol=1e-12)


def test_lroc_nac_usgs_coefficients_in_degrees() -> None:
    """Check the angle convention and coefficient order of the NAC fits."""
    # Use distinct i, e, g to detect interchanged incidence and emission.
    u, v, g = cos(radians(25)), cos(radians(40)), radians(47)
    assert radiance_factor(u, v, g, "lroc4") == pytest.approx(0.053388864544)
    assert radiance_factor(u, v, g, "lroc7") == pytest.approx(0.071976682133)
    # ISIS standard geometry.
    assert radiance_factor(cos(pi / 6), 1, pi / 6, "lroc4") == pytest.approx(0.050752157888)


def test_shkuratov_disk_at_bisector_and_opposition() -> None:
    """Match the phase function at the bisector and at zero phase."""
    p = ShkuratovParameters.lola_1064(normal_albedo=0.25)
    g = pi / 3
    # At beta=0 and gamma=g/2, Akimov disk equals unity.
    phase = (exp(-17.0906 * g) + 2.3736 * exp(-0.6814 * g)) / 3.3736
    value = radiance_factor(cos(g / 2), cos(g / 2), g, "shkuratov", parameters=p)
    assert value == pytest.approx(0.25 * phase)
    assert radiance_factor(0.4, 0.4, 0, "shkuratov", parameters=p) == pytest.approx(0.25)


def test_shkuratov_off_plane_disk() -> None:
    """Compare the Akimov disk term to its off-plane analytic expression."""
    g, beta, gamma = np.deg2rad([61, 28, -10])
    u, v = cos(beta) * cos(g - gamma), cos(beta) * cos(gamma)
    p = ShkuratovParameters(normal_albedo=1, mu1=0, mu2=0)
    disk = (
        cos(g / 2)
        * cos((gamma - g / 2) * pi / (pi - g))
        * cos(beta) ** (0.52 * g / (pi - g))
        / cos(gamma)
    )
    assert radiance_factor(u, v, g, "shkuratov", parameters=p) == pytest.approx(disk)


def test_hapke_smooth_opposition_and_zero_albedo() -> None:
    """Verify the smooth isotropic limit and the zero-albedo case."""
    # Isotropic particles with no surge and normal geometry give w H(1)^2/8.
    p = HapkeParameters(w=0.5, b=0, b0=0, roughness_deg=0)
    r = (1 - sqrt(0.5)) / (1 + sqrt(0.5))
    h = 1 / (1 - 0.5 * (r + 0.5 * (1 - 2 * r) * log(2)))
    assert radiance_factor(1, 1, 0, parameters=p) == pytest.approx(h * h / 16)
    assert radiance_factor(1, 1, 0, parameters=HapkeParameters(w=0)) == 0


def test_hapke_highland_regression() -> None:
    """Preserve highland radiance at grazing incidence and opposition."""
    # Near-horizon light and a large emission angle exercise shadowing.
    value = radiance_factor(cos(radians(89)), cos(radians(70)), radians(50))
    assert value == pytest.approx(0.00345296797456)
    assert radiance_factor(1, 1, 0) == pytest.approx(0.206902046367)


def test_invalid_input() -> None:
    """Reject invalid directions, phases and model parameters."""
    with pytest.raises(ValueError):
        radiance_factor(0.5, 1, 60, "lroc4")
    with pytest.raises(ValueError):
        shade([0, 1], [0, 1], [0, 1])
    with pytest.raises(ValueError):
        radiance_factor(1, 1, 0, "unknown")
    with pytest.raises(ValueError):
        HapkeParameters(w=1.5)
    with pytest.raises(ValueError):
        ShkuratovParameters(nu=-1)
    with pytest.raises(TypeError):
        radiance_factor(1, 1, 0, "shkuratov", parameters=HapkeParameters())

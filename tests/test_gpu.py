"""Exercise the actual compute shader with EGL hardware or Mesa software."""

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest

from lunar_sim.gpu import GPUPhotometry, software_renderer
from lunar_sim.photometry import MODELS, HapkeParameters, ShkuratovParameters, shade


@pytest.fixture(scope="module")
def gl() -> Iterator[GPUPhotometry]:
    """Share a compute context for this module and release it after use."""
    with GPUPhotometry(require_hardware=False) as instance:
        yield instance


@pytest.mark.parametrize("model", MODELS)
def test_all_models_match_cpu(gl: GPUPhotometry, model: str) -> None:
    """Compare broadcast inputs and a partial work group to the CPU backend."""
    # Nonmultiples of 128 exercise the final partially occupied work group.
    rng = np.random.default_rng(42)
    normals, sun, view = rng.normal(size=(3, 31, 41, 3))
    args = normals, sun, view, model
    vis = rng.uniform(-0.25, 1.25, size=(31, 1))
    albedo = rng.uniform(-0.25, 1.25, 41)
    result = gl.shade(*args, visibility=vis, relative_albedo=albedo)
    assert result.dtype == np.float32
    assert result.shape == (31, 41)
    np.testing.assert_allclose(
        result, shade(*args, visibility=vis, relative_albedo=albedo), atol=1e-5, rtol=1e-4
    )
    for vector in ([0, 0, 0], [0, 0, -1]):
        assert gl.shade([0, 0, 1], vector, [0, 0, 1], model) == 0
    assert gl.shade([0, 0, 1], [0, 0, 1], [0, 0, 1], model, visibility=0) == 0


@pytest.mark.parametrize("model", MODELS)
def test_grazing_sun_limb_and_opposition(gl: GPUPhotometry, model: str) -> None:
    """Check numerical parity near grazing incidence and opposition."""
    elevation = np.deg2rad([0.0001, 0.001, 0.01, 0.1, 1, 15, 80, 90])
    directions = np.column_stack((np.cos(elevation), np.zeros_like(elevation), np.sin(elevation)))
    for sign in (-1, 1):
        inputs = ([0, 0, 1], directions[:, None], directions[None] * [sign, 1, 1], model)
        y = gl.shade(*inputs)
        assert np.isfinite(y).all() and (y >= 0).all()
        # At a 0.001 degree elevation on both sides, the Akimov exponent
        # can exceed 46000 and amplify a one-ULP difference in cos(beta).
        np.testing.assert_allclose(y, shade(*inputs), atol=4e-5, rtol=2e-4)


@pytest.mark.parametrize(
    "model,params",
    [
        ("hapke", HapkeParameters(w=0.15, roughness_deg=0, b0=0)),
        ("shkuratov", ShkuratovParameters.lola_1064(0.16)),
    ],
)
def test_custom_parameters(
    gl: GPUPhotometry, model: str, params: HapkeParameters | ShkuratovParameters
) -> None:
    """Pass nondefault material parameters through both backends."""
    args = ([0, 0, 1], [0.2, 0.3, 0.004], [-1, 0, 0.1], model)
    y = gl.shade(*args, parameters=params)
    np.testing.assert_allclose(y, shade(*args, parameters=params), atol=1e-5)


def test_empty_batch_chunking_and_profile(
    gl: GPUPhotometry, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Check empty inputs, split batches and per-stage timing output."""
    empty = gl.shade(np.empty((0, 3)), [0, 0, 1], [0, 0, 1])
    assert empty.shape == (0,)
    monkeypatch.setattr(gl, "_limit", 131)
    normals, sun, view = np.random.default_rng(3).normal(size=(3, 512, 3))
    args = normals, sun, view, "hapke"
    y, stages = gl.profile(*args)
    assert set(stages) == {"pack", "upload", "dispatch", "readback"}
    assert all(t >= 0 for t in stages.values())
    np.testing.assert_allclose(y, shade(*args), atol=2e-6)


def test_errors_and_thread_ownership(gl: GPUPhotometry) -> None:
    """Reject bad models, incompatible parameters and cross-thread access."""
    x = [0, 0, 1]
    with pytest.raises(ValueError):
        gl.shade(x, x, x, "unknown")
    with pytest.raises(TypeError):
        gl.shade(x, x, x, "hapke", parameters=ShkuratovParameters())
    with pytest.raises(ValueError):
        gl.shade([0, 1], x, x)
    with ThreadPoolExecutor(max_workers=1) as pool, pytest.raises(RuntimeError, match="thread"):
        pool.submit(gl.shade, x, x, x).result()


def test_gpu_mode_refuses_software(monkeypatch: pytest.MonkeyPatch) -> None:
    """Require a hardware renderer when GPU mode is requested."""
    assert software_renderer("llvmpipe (LLVM 19.1.7, 256 bits)")
    assert not software_renderer("Mesa Intel(R) Arc(tm) A770 Graphics")
    monkeypatch.setattr("lunar_sim.gpu.software_renderer", lambda name: True)
    with pytest.raises(RuntimeError, match="GPU required"):
        GPUPhotometry()

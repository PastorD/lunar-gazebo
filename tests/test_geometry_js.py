"""Cross-check the live field-guide geometry against the actual Python meshes."""

import json
import shutil
import subprocess
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from lunar_sim.terrain import Crater, Rock, _boulder, lifetime_myr
from tools.geometry_inputs import crater_lifetimes, rock_pack

NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="Node.js is needed to run the browser code")
ROOT = Path(__file__).resolve().parents[1]


def evaluate(expression: str, data: Sequence[Sequence[object]]) -> list[Any]:
    """Run one geometry expression per input in Node and decode its JSON output."""
    script = f"""
    require('./web/geometry.js');
    const inputs = JSON.parse(require('node:fs').readFileSync(0, 'utf8'));
    const output = inputs.map(args => {{ {expression} }});
    console.log(JSON.stringify(output));
    """
    assert NODE is not None
    result = subprocess.run(
        [NODE, "-e", script],
        cwd=ROOT,
        text=True,
        input=json.dumps(data),
        capture_output=True,
        check=True,
        timeout=30,
    )
    return json.loads(result.stdout)


def test_craters() -> None:
    """Match browser crater profiles and lifetimes to the Python model."""
    args = [
        (d, ratio, age)
        for ratio in [0.06, 0.1, 0.11, 0.125, 0.16]
        for d in [0.5, 1, 3.5, 10, 12]
        for age in [0, 0.11, 0.5, 0.75, 1]
    ]
    outputs = evaluate(
        """const c = LunarGeometry.crater(...args);
           return [Array.from(c.profile), c.lifetime, c.age];""",
        args,
    )
    for (d, ratio, fraction), (z, lifetime, age) in zip(args, outputs, strict=True):
        expected = Crater(0, 0, d, lifetime_myr(d) * fraction, ratio, 42)
        assert lifetime == pytest.approx(lifetime_myr(d))
        assert age == pytest.approx(expected.age_myr)
        np.testing.assert_allclose(z, expected.profile, atol=1e-10, rtol=0)


def test_half_frame_ties() -> None:
    """Match interpolation at exact and nearly exact half-frame ages."""
    # 1095 steps at fresh d/D 0.11 place both 10% and 70% at half frames.
    # 1225 steps at 0.12 expose cases when the age round trip nudges a tie.
    args = [
        (tick / 10, ratio, fraction, t)
        for ratio, fraction in [(0.11, 0.1), (0.11, 0.7), (0.12, 0.18), (0.12, 0.82)]
        for tick, t in crater_lifetimes().items()
    ]
    outputs = evaluate("return LunarGeometry.crater(...args).profile[0];", args)
    for (d, ratio, fraction, _), floor in zip(args, outputs, strict=True):
        expected = Crater(0, 0, d, lifetime_myr(d) * fraction, ratio, 42)
        assert floor == pytest.approx(expected.profile[0], abs=1e-10)


def test_rock_triangles() -> None:
    """Compare ordered triangle corners across seeds, sizes and resolutions."""
    args = [
        (0, 0.07, False, 0.025),
        (42, 0.22, True, 0.025),
        (8, 0.45, True, 0.0625),
        (5, 0.45, False, 0.125),
        (63, 0.60, False, 0.0625),
        (12, 0.80, True, 0.125),
        (19, 2.0, False, 0.5),
    ]
    outputs = evaluate(
        """const mesh = LunarGeometry.rock(...args);
           return [Array.from(mesh.vertices), Array.from(mesh.faces)];""",
        [(rock_pack(seed), d, ejecta, step) for seed, d, ejecta, step in args],
    )
    # Compare ordered triangle corners because Python splits vertices at UV seams.
    for (seed, d, ejecta, step), (vertices, faces) in zip(args, outputs, strict=True):
        rock = Rock(0, 0, 0, d, seed, 123 if ejecta else None)
        v, f, _, _ = _boulder(rock, step)
        actual = np.asarray(vertices).reshape(-1, 3)[np.asarray(faces).reshape(-1, 3)]
        np.testing.assert_allclose(actual, v[f], atol=1e-8, rtol=0)


def test_rock_stages_share_dimensions() -> None:
    """Keep rock dimensions fixed as the geometry gains detail."""
    pack = rock_pack(37)
    outputs = evaluate(
        """const mesh = LunarGeometry.rock(...args);
           return [Array.from(mesh.vertices), mesh.exposure];""",
        [(pack, 1.0, True, 0.025, stage) for stage in range(4)],
    )
    previous = None
    for vertices, exposure in outputs:
        v = np.asarray(vertices).reshape(-1, 3)
        assert np.max(np.linalg.norm(v[:, :2], axis=1)) == pytest.approx(0.5)
        assert v[:, 2].min() == pytest.approx(-0.22)
        assert v[:, 2].max() == pytest.approx(exposure)
        if previous is not None:
            assert not np.allclose(v, previous)
        previous = v


def test_crater_export() -> None:
    """Check the extent, resolution and relief of an exported crater."""
    summary = evaluate(
        """const c = LunarGeometry.crater(...args);
           const {vertices:v, faces:f} = LunarGeometry.craterMesh(args[0], c.profile);
           const i = 3*(100*201+100);
           return [v.length/3, f.length/3, v[0], v[i+2], v[i+3*40+2], v.at(-2), v.at(-1)];""",
        [[4.0, 0.1, 0]],
    )[0]
    assert summary == pytest.approx([40401, 80000, -5, -0.32, 0.08, 5, 0])

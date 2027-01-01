"""Verify the documented traverse against its archived Gazebo telemetry."""

import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import pytest

from lunar_sim import dem
from tools.compare_soil import MODES, compare, first_crossing, reactions

DOCS = Path(__file__).resolve().parents[1] / "docs"


def test_first_passage() -> None:
    """Interpolate the earliest sector crossing even after a reversal."""
    t = np.array([1.0, 3.0, 5.0, 7.0])
    x = np.array([1.0, 3.0, 1.0, 4.0])
    assert first_crossing(t, x, 2) == 2
    with pytest.raises(ValueError, match="No crossing"):
        first_crossing(t, x, 5)


def test_incomplete_frame(tmp_path: Path) -> None:
    """Reject reaction samples with missing wheel forces."""
    path = tmp_path / "forces.csv"
    path.write_text("time_s,wheel,fz,sinkage\n0,front_left_wheel,200,0.01\n")
    with pytest.raises(ValueError, match="six wheels"):
        reactions(path, 0, 1)


def test_published_soil_data(tmp_path: Path) -> None:
    """Reproduce published metrics and repeatability bounds from archived runs."""
    with ZipFile(DOCS / "results/soil-traverse.zip") as archive:
        archive.extractall(tmp_path)
    actual = compare(tmp_path)
    published = json.loads((DOCS / "results/soil-traverse.json").read_text())
    assert actual["config"] == published["config"]
    assert actual["dem_sources"] == published["dem_sources"]
    assert actual["sector_m"] == published["sector_m"] == [2, 10]
    repeat = json.loads((DOCS / "results/soil-repeat.json").read_text())
    region = dem.FINE["A310"]
    assert actual["dem_sources"] == {
        dem.BASE: dem.BASE_SHA,
        f"{region.url}#A310_GLDELEV_005.tif": region.sha256,
    }
    repeated = compare(tmp_path / "repeat")
    for key in ("config", "sector_m", "dem_sources"):
        assert repeated[key] == repeat[key] == actual[key]
    doc = (DOCS / "soil.md").read_text()
    endpoints, speeds = {}, {}
    for mode in MODES:
        row = actual["models"][mode]
        assert ("contact" in row) == (mode != "rigid")
        assert ("tracks" in row) == (mode == "scm")
        for measured, report in ((actual, published), (repeated, repeat)):
            run = measured["models"][mode]
            saved = report["models"][mode]
            assert run.keys() == saved.keys()
            for key, value in run.items():
                assert saved[key] == pytest.approx(value, rel=1e-10)
        second = repeated["models"][mode]
        endpoints[mode] = abs(second["east_m"][-1] - row["east_m"][-1])
        speeds[mode] = abs(second["sector_speed_m_s"] - row["sector_speed_m_s"])
        assert f"{second['east_m'][-1]:.3f} m" in doc
        name = {"rigid": "Rigid", "bekker-wong": "Bekker–Wong", "scm": "SCM, 2 cm"}[mode]
        dt = row["exit_s"] - row["entry_s"]
        at_5s = row["time_s"].index(5)
        assert (
            f"| {name} | {row['east_m'][at_5s]:.3f} m | {row['east_m'][-1]:.3f} m | "
            f"{row['north_m'][-1]:.3f} m | {dt:.3f} s | {row['sector_speed_m_s']:.3f} m/s |"
        ) in doc
        if "contact" in row:
            c = row["contact"]
            assert (
                f"| {name} | {c['frames']} | {c['mean_fz_N']:,.1f} N | {c['std_fz_N']:.1f} N | "
                f"{c['median_intrusion_mm']:.2f} mm | {c['p95_intrusion_mm']:.2f} mm |"
            ) in doc
    # Verify both reported maxima against the two independent sets of telemetry.
    assert (
        max(endpoints, key=endpoints.__getitem__) == max(speeds, key=speeds.__getitem__) == "rigid"
    )
    assert f"{1000 * max(endpoints.values()):.1f} mm in the eastward endpoint" in doc
    assert f"{1000 * max(speeds.values()):.1f} mm/s in mean east speed" in doc
    track = actual["models"]["scm"]["tracks"]
    assert f"{track['cells']:,} depressed cells" in doc
    for statistic in ("median_depth_mm", "p95_depth_mm", "peak_depth_mm"):
        assert f"{track[statistic]:.2f} mm" in doc

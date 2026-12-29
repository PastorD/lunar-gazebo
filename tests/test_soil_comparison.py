"""Verify the documented traverse against its archived Gazebo telemetry."""

import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import pytest

from tools.compare_soil import MODES, compare, first_crossing, reactions

DOCS = Path(__file__).resolve().parents[1] / "docs"


def test_first_passage():
    t = np.array([1.0, 3.0, 5.0, 7.0])
    x = np.array([1.0, 3.0, 1.0, 4.0])
    assert first_crossing(t, x, 2) == 2
    with pytest.raises(ValueError, match="No crossing"):
        first_crossing(t, x, 5)


def test_incomplete_frame(tmp_path):
    path = tmp_path / "forces.csv"
    path.write_text("time_s,wheel,fz,sinkage\n0,front_left_wheel,200,0.01\n")
    with pytest.raises(ValueError, match="six wheels"):
        reactions(path, 0, 1)


def test_published_soil_data(tmp_path):
    with ZipFile(DOCS / "results/soil-traverse.zip") as archive:
        archive.extractall(tmp_path)
    actual = compare(tmp_path)
    published = json.loads((DOCS / "results/soil-traverse.json").read_text())
    assert actual["config"] == published["config"]
    assert actual["dem_sources"] == published["dem_sources"]
    assert actual["sector_m"] == published["sector_m"] == [2, 10]
    repeat = json.loads((DOCS / "results/soil-repeat.json").read_text())
    assert actual["config"] == repeat["config"]
    assert actual["dem_sources"] == repeat["dem_sources"]
    doc = (DOCS / "soil.md").read_text()
    for mode in MODES:
        row = actual["models"][mode]
        saved = published["models"][mode]
        assert ("contact" in row) == (mode != "rigid")
        assert ("tracks" in row) == (mode == "scm")
        assert row.keys() == saved.keys()
        for key, value in row.items():
            assert saved[key] == pytest.approx(value, rel=1e-10)
        second = repeat["models"][mode]
        assert abs(second["east_m"][-1] - row["east_m"][-1]) < 0.02
        assert f"{second['east_m'][-1]:.3f} m" in doc
        assert round(second["sector_speed_m_s"], 3) == round(row["sector_speed_m_s"], 3)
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
    track = actual["models"]["scm"]["tracks"]
    assert f"{track['cells']:,} depressed cells" in doc
    for statistic in ("median_depth_mm", "p95_depth_mm", "peak_depth_mm"):
        assert f"{track[statistic]:.2f} mm" in doc

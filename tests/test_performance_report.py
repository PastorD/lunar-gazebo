"""Aggregation checks independent of a Jetty installation or DEM downloads."""

import csv
import json
from pathlib import Path

import pytest

from tools.performance_report import Record, write_report


def trial(
    profile: str, repeat: int, wall_s: float, *, sim_s: float = 2.0, soil: str = "scm"
) -> Record:
    """Return one synthetic benchmark run with internally consistent timings."""
    return {
        "soil": soil,
        "profile": profile,
        "repeat": repeat,
        "sim_s": sim_s,
        "wall_s": wall_s,
        "rtf": sim_s / wall_s,
        "distance_m": 1.5,
        "displacement_m": 1.2,
        "setup_s": 12.0,
        "start_s": 1.0,
        "end_s": 1.0 + sim_s,
        "stages": {},
        "rates": {},
        "renderer": "",
        "warnings": [],
    }


def test_overlapping_stages_rates_and_raw_trials(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Check stage normalization, sensor rates and raw data across report formats."""
    first, second = trial("full", 1, 4), trial("full", 2, 1, sim_s=1)
    first.update(
        stages={
            "server": {"calls": 2000, "wall_s": 3.0},
            "photo.camera.left": {"calls": 2, "wall_s": 2.5},
        },
        rates={"left": {"count": 2, "target_hz": 2}},
        renderer="Mesa",
        warnings=["Low rate"],
        metadata={"extra": 1},
    )
    second.update(
        stages={
            "server": {"calls": 1000, "wall_s": 0.5},
            "terrain.refresh": {"calls": 0, "wall_s": 0.0},
        },
        rates={"left": {"count": 2, "target_hz": 2}},
    )
    trials = [first, second]
    out = tmp_path / "bench"
    result = write_report(out, {"cpu": "test"}, {"speed": 0.8}, trials)
    assert json.loads((out / "summary.json").read_text()) == result
    assert result["trials"] == trials and not result["increments"]
    (summary,) = result["summaries"]
    assert summary["rtf"] == {"median": 0.75, "q25": 0.625, "q75": 0.875, "iqr": 0.25}
    assert summary["rates"]["left"]["sim_hz"]["median"] == 1.5
    assert summary["rates"]["left"]["wall_hz"]["median"] == 1.25
    server = summary["stages"]["server"]
    assert server["ms_per_sim_s"]["median"] == 1000
    assert server["ms_per_call"]["median"] == 1
    assert summary["stages"]["photo.camera.left"]["trials"] == 1
    assert summary["stages"]["terrain.refresh"]["ms_per_call"] is None
    with (out / "trials.csv").open() as stream:
        a, b = csv.DictReader(stream)
    assert a["stages.photo.camera.left.wall_s"] == "2.5"
    assert b["stages.photo.camera.left.wall_s"] == ""
    assert b["rates.left.count"] == "2"
    assert "0.750" in capsys.readouterr().out
    md = (out / "report.md").read_text()
    assert all(text in md for text in ("Low rate", "Mesa", "photo.camera.left", "overlap"))


def test_paired_differences_preserve_sign_and_match_repeat_and_soil(tmp_path: Path) -> None:
    """Compute signed changes for matching trials before taking medians."""
    # Paired median = -500 ms/s. Subtracting separate profile medians would give zero.
    runs = [
        trial("lidar", 3, 7),
        trial("physics", 1, 4),
        trial("physics", 2, 6),
        trial("physics", 3, 8),
        trial("lidar", 2, 2.5, sim_s=1),
        trial("lidar", 1, 6),
        trial("native", 3, 10),
        trial("full", 3, 9),
        trial("native", 4, 10),
        trial("physics", 1, 7, soil="rigid"),
        trial("full", 1, 4, soil="rigid"),
    ]
    data = write_report(tmp_path, {}, {}, runs)
    (change,) = data["soil_changes"]
    assert change["pairs"] == [1] and change["profile"] == "physics"
    assert change["soil"] == "scm" and change["ms_per_sim_s"]["median"] == -1500
    rows = data["increments"]
    assert [r["profile"] for r in rows] == ["lidar", "native", "full"]
    assert [r["pairs"] for r in rows] == [[1, 2, 3], [3], [3]]
    assert [r["ms_per_sim_s"]["median"] for r in rows] == [-500, 1500, -500]


def test_empty_or_duplicate_trials(tmp_path: Path) -> None:
    """Reject missing runs and repeated trial identities."""
    with pytest.raises(ValueError, match="No completed"):
        write_report(tmp_path, {}, {}, [])
    with pytest.raises(ValueError, match="Duplicate"):
        write_report(tmp_path, {}, {}, [trial("physics", 1, 3)] * 2)

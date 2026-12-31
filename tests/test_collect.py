"""Plan, record and recover a short traverse with the real ray sensors."""

import json
import tomllib
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import pytest
from rosbags.rosbag2 import Reader

from lunar_sim import world
from lunar_sim.collect import Campaign, run


class Grid:
    datum, sources = 0, {"test": "test"}
    product, site = "PGDA 104", "A310"

    def __init__(self, *args):
        pass

    def __call__(self, x, y):
        return 0.01 * np.asarray(x) + 0.012 * np.asarray(y)


def test_collect(tmp_path, monkeypatch):
    monkeypatch.setattr(world, "PolarDEM", Grid)
    out = tmp_path / "survey"
    cfg = Campaign(
        count=1,
        min_distance_m=4,
        max_distance_m=4,
        area_m=(-12, -12, 12, 12),
        motion_hz=4,
        lidar_columns=256,
        width=64,
        rock_density=0,
        crater_density=0,
    )

    def collect(**kwargs):
        return run(cfg, out, tmp_path, **kwargs)

    plan = collect(plan_only=True)
    assert plan["recordings"] == 0 and plan["total_planned_m"] == pytest.approx(4)
    assert not list(out.glob("route_*"))
    assert "DEM hillshade" in (out / "report.html").read_text()
    assert (plan["dem_product"], plan["dem_region"]) == ("PGDA 104", "A310")
    with pytest.raises(FileExistsError):
        collect()
    with pytest.raises(ValueError, match="unchanged"):
        run(replace(cfg, waypoint_seed=3), out, tmp_path, resume=True)
    # An omitted shadow mode must never silently select ground masking.
    del plan["config"]["rock_shadows"]
    (out / "plan.json").write_text(json.dumps(plan))
    with pytest.raises(ValueError, match="unchanged"):
        run(replace(cfg, rock_shadows="ground"), out, tmp_path, resume=True)
    recorded = collect(resume=True)
    assert recorded["recordings"] == 1 and recorded["total_recorded_m"] == pytest.approx(4)
    r = recorded["routes"][0]
    assert r["planned_intrusions"] == 0 and r["valid_points"] > 0
    assert (out / "overview.svg").read_text().count('class="track"') == 1
    assert len((out / "waypoints.csv").read_text().splitlines()) == 2
    assert json.loads((out / "summary.json").read_text()) == recorded
    folder = out / "route_001"
    with Reader(folder / "bag") as reader:
        assert len(reader.connections) == 9
        assert reader.message_count == sum(r["topic_counts"].values())
    (path,) = (folder / "bag").glob("*.mcap")
    mtime = path.stat().st_mtime_ns
    assert collect(resume=True) == recorded
    assert path.stat().st_mtime_ns == mtime
    with path.open("ab") as stream:
        stream.write(b"damage")
    with pytest.raises(ValueError, match="Damaged"):
        collect(resume=True)


def test_defaults():
    config = tomllib.loads(Path("configs/trajectories.toml").read_text())
    assert config == json.loads(json.dumps(asdict(Campaign())))
    assert config["record"] is True


@pytest.mark.parametrize(
    "override",
    [
        {"min_distance_m": 110},
        {"max_distance_m": float("inf")},
        {"lidar_columns": -1},
        {"motion_hz": 20, "camera_hz": 3},
        {"count": 0},
        {"record": "false"},
        {"rock_shadows": "invalid"},
    ],
)
def test_bad_input(override):
    with pytest.raises(ValueError):
        Campaign(**override)

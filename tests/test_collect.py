"""Plan, record and recover a short traverse with the real ray sensors."""

import json
import os
import tomllib
from dataclasses import asdict, replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml

from lunar_sim import world
from lunar_sim.collect import Campaign, run


class Grid:
    """A sloping plane independent of the downloadable DEM files."""

    datum, sources = 0, {"test": "test"}
    product, site = "PGDA 104", "A310"

    def __init__(self, *args: object) -> None:
        pass

    def __call__(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Return the elevation of the test plane in metres."""
        return 0.01 * np.asarray(x) + 0.012 * np.asarray(y)


@pytest.fixture
def campaign(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Campaign:
    """Prepare a four metre route on a deterministic terrain fixture."""
    monkeypatch.setattr(world, "PolarDEM", Grid)
    return Campaign(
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


def test_plan(campaign: Campaign, tmp_path: Path) -> None:
    """Plan without ROS and refuse changed inputs or an accidental overwrite."""
    cfg = campaign
    out = tmp_path / "survey"
    plan = run(cfg, out, tmp_path, plan_only=True)
    assert plan["recordings"] == 0 and plan["total_planned_m"] == pytest.approx(4)
    assert not list(out.glob("route_*"))
    assert "DEM hillshade" in (out / "report.html").read_text()
    assert (plan["dem_product"], plan["dem_region"]) == ("PGDA 104", "A310")
    with pytest.raises(FileExistsError):
        run(cfg, out, tmp_path)
    with pytest.raises(ValueError, match="unchanged"):
        run(replace(cfg, waypoint_seed=3), out, tmp_path, resume=True)
    # An omitted shadow mode must never silently select ground masking.
    del plan["config"]["rock_shadows"]
    (out / "plan.json").write_text(json.dumps(plan))
    with pytest.raises(ValueError, match="unchanged"):
        run(replace(cfg, rock_shadows="ground"), out, tmp_path, resume=True)


def test_collect(campaign: Campaign, tmp_path: Path) -> None:
    """Record via DDS, resume without rewriting, and reject a damaged MCAP."""
    pytest.importorskip("rclpy")
    out = tmp_path / "survey"

    def collect() -> dict[str, Any]:
        """Resume this survey using its saved plan and existing recordings."""
        return run(campaign, out, tmp_path, resume=True)

    run(campaign, out, tmp_path, plan_only=True)
    recorded = collect()
    assert recorded["recordings"] == 1 and recorded["total_recorded_m"] == pytest.approx(4)
    r = recorded["routes"][0]
    assert r["planned_intrusions"] == 0 and r["valid_points"] > 0
    assert (out / "overview.svg").read_text().count('class="track"') == 1
    assert len((out / "waypoints.csv").read_text().splitlines()) == 2
    assert json.loads((out / "summary.json").read_text()) == recorded
    folder = out / "route_001"
    meta = yaml.safe_load((folder / "bag" / "metadata.yaml").read_text())[
        "rosbag2_bagfile_information"
    ]
    assert len(meta["topics_with_message_count"]) == 9
    assert meta["message_count"] == sum(r["topic_counts"].values())
    assert r["topic_counts"]["/odom"] == round(r["duration_s"] * campaign.motion_hz) + 1
    (path,) = (folder / "bag").glob("*.mcap")
    mtime = path.stat().st_mtime_ns
    assert collect() == recorded
    assert path.stat().st_mtime_ns == mtime
    with path.open("ab") as stream:
        stream.write(b"damage")
    with pytest.raises(ValueError, match="Damaged"):
        collect()


def test_defaults() -> None:
    """Keep the supplied campaign in sync with the CLI defaults."""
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
def test_bad_input(override: dict[str, Any]) -> None:
    """Fail before planning when campaign parameters are invalid."""
    with pytest.raises(ValueError):
        Campaign(**override)


def test_parallel(tmp_path: Path) -> None:
    """Keep clocks, poses and sensors separate when two jobs record concurrently."""
    pytest.importorskip("rclpy")
    cache = Path(os.environ.get("LUNAR_DEM_CACHE", world.Config.cache))
    if not (cache / "A310_GLDELEV_005.tif").is_file() or not (cache / "ldem.img").is_file():
        pytest.skip("Needs the Mons Mouton DEM cache")
    campaign = Campaign(
        count=2,
        min_distance_m=8,
        max_distance_m=8,
        area_m=(-20, -20, 20, 20),
        motion_hz=4,
        width=64,
        lidar_columns=256,
    )
    result = run(campaign, tmp_path / "parallel", cache, workers=2)
    assert result["recordings"] == 2
    for route in result["routes"]:
        counts = route["topic_counts"]
        assert counts["/tf_static"] == 1
        assert (
            counts["/clock"]
            == counts["/odom"]
            == round(route["duration_s"] * campaign.motion_hz) + 1
        )


def test_missing_recorder(
    campaign: Campaign, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Keep the saved plan resumable when the ROS CLI is unavailable."""
    monkeypatch.setenv("PATH", "")
    out = tmp_path / "no-ros"
    with pytest.raises(RuntimeError, match="--plan-only"):
        run(campaign, out, tmp_path)
    assert (out / "plan.json").is_file()
    assert not list(out.glob("*route_*"))
    assert run(campaign, out, tmp_path, resume=True, plan_only=True)["recordings"] == 0


def test_failed_capture(
    campaign: Campaign, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Clean up the recorder and reject a partial episode when rendering fails."""
    pytest.importorskip("rclpy")
    from lunar_sim.render import RaySensors

    def broken_camera(self: RaySensors, *args: object, **kwargs: object) -> None:
        """Fail after the first motion sample has been published."""
        raise RuntimeError("interrupted exposure")

    monkeypatch.setattr(RaySensors, "camera", broken_camera)
    out = tmp_path / "interrupted"
    with pytest.raises(RuntimeError, match="interrupted exposure"):
        run(campaign, out, tmp_path)
    assert (out / "plan.json").is_file()
    assert not list(out.glob("*route_*"))

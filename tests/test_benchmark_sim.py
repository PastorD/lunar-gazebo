"""Drive timing with synthetic clock readings. The Jetty run is in tools.ci_smoke."""

from pathlib import Path

import pytest

from lunar_sim.timing import DriveWindow
from tools.benchmark_sim import options, schedule


def test_window_uses_received_poses_and_clips_work(tmp_path: Path) -> None:
    """Count only poses, stage work and sensor events inside the drive window."""
    w = DriveWindow(tmp_path, warmup=2, duration=4)
    w.pose(41, 90, (-3, 0))
    w.pose(42, 99, (-1, 0))
    w.pose(43, 100, (0, 0))
    w.pose(43, 100.1, (100, 0))  # repeated message
    w.pose(45, 104, (3, 0))
    assert not w.done
    w.pose(47, 108, (3, 4))
    w.pose(48, 109, (8, 9))  # shutdown
    assert w.done
    w.spans = [("a", 97, 102), ("a", 106, 115), ("b", 96, 99)]
    w.events["terrain.roll"] = [98, 102, 110]
    w.events["terrain.surface"] = [104, 106]
    w.events["photo.left"] = [98, 100, 101, 105, 107, 108, 110]
    rows = (
        "time_s,calls,wall_s,contact_calls,contact_s\n"
        "43,1,1,6,0.1\n45,2,0.5,12,0.2\n47,3,1,18,0.3\n48,4,0.6,24,0.1\n"
    )
    for name in ("server", "rocker", "soil", "render"):
        (tmp_path / f"{name}.csv").write_text(rows)
    t = w.results("scm", {"photo.left": 1, "native.os1": 10})
    assert t["rolls"] == 1 and t["surface_updates"] == 2
    assert t["rtf"] == 0.5 and t["pose_count"] == 3
    assert t["distance_m"] == 7 and t["displacement_m"] == 5
    assert t["rates"]["photo.left"]["count"] == 4
    assert len(t["warnings"]) == 1 and "native.os1" in t["warnings"][0]
    assert t["stages"]["a"] == {"calls": 2, "wall_s": 4}
    assert "b" not in t["stages"]
    assert t["stages"]["native.render"] == {"calls": 5, "wall_s": 1.5}
    assert t["stages"]["soil.contact"] == {"calls": 30, "wall_s": 0.5}


def test_incomplete_stalled_and_missing_plugin(tmp_path: Path) -> None:
    """Distinguish an early stop, a stalled rover and missing plugin timers."""
    w = DriveWindow(tmp_path, 0, 1)
    w.pose(0, 10, (0, 0))
    with pytest.raises(RuntimeError, match="stopped"):
        w.results("rigid", {})
    w.pose(1, 11, (0.001, 0))
    with pytest.raises(RuntimeError, match="travel"):
        w.results("rigid", {})
    w = DriveWindow(tmp_path, 0, 1)
    w.pose(0, 10, (0, 0))
    w.pose(1, 11, (-0.5, 0))
    with pytest.raises(RuntimeError, match="Rebuild"):
        w.results("rigid", {})
    for name in ("server", "rocker"):
        (tmp_path / f"{name}.csv").write_text("time_s,calls,wall_s\n1,1000,0.1\n")
    trial = w.results("rigid", {"native.os1": 10})
    assert "soil" not in trial["stages"]
    assert any("render timer" in warning for warning in trial["warnings"])


def test_drive_plan() -> None:
    """Check the default trial order and the reversed second sweep."""
    a = options([])
    assert a.speed > 0 and a.rtf_limit == 0 and a.warmup > 0
    assert list(schedule(a)) == [(i, "scm", "full") for i in range(1, 4)]
    cases = list(schedule(options(["--profile", "sweep", "--all-soils", "--repeat", "2"])))
    assert len(cases) == 24
    assert [c[1:] for c in cases[:12]] == [c[1:] for c in reversed(cases[12:])]
    assert len(set(cases)) == 24


@pytest.mark.parametrize(
    "args",
    ["--speed 0", "--duration nan", "--warmup -1", "--repeat 0", "--duration 0", "--rtf-limit -1"],
)
def test_invalid_options(args: str) -> None:
    """Reject invalid timing and speed settings before a drive begins."""
    with pytest.raises(SystemExit):
        options(args.split())

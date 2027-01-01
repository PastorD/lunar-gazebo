"""Check version consistency across the Python package, CLIs and Gazebo build."""

import re
import sys
import tomllib
from collections.abc import Callable
from pathlib import Path

import pytest

from lunar_sim import __version__, cli, collect

ROOT = Path(__file__).resolve().parents[1]


def test_package_versions() -> None:
    """Keep Python, lockfile and CMake versions synchronized."""
    project = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
    lock = tomllib.loads((ROOT / "uv.lock").read_text())
    (package,) = (p for p in lock["package"] if p["name"] == project["name"])
    cmake = (ROOT / "CMakeLists.txt").read_text()
    assert __version__ == package["version"] == project["version"]
    assert re.search(rf"project\(lunar_gazebo VERSION {re.escape(__version__)}\s", cmake)


@pytest.mark.parametrize("command", [cli.main, collect.main])
def test_version_flag(
    command: Callable[[], object],
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Print the package version and exit successfully from each CLI."""
    monkeypatch.setattr(sys, "argv", ["lunar", "--version"])
    with pytest.raises(SystemExit) as exit_:
        command()
    assert exit_.value.code == 0
    assert capsys.readouterr().out.strip() == f"lunar-gazebo {__version__}"

"""Drive a user-supplied URDF across a rolling-window boundary on Gazebo Jetty."""

import csv
import signal
import subprocess
import time
from pathlib import Path
from statistics import mean

from tools.ci_smoke import ROOT, argv


def verify(out: Path) -> None:
    """Check Scout travel and sustained wheel loads across a terrain update."""
    with (out / "motion.csv").open() as f:
        rows = list(csv.DictReader(f))
    end = rows[-1]
    travel = float(end["x_m"]) - float(rows[0]["x_m"])
    assert float(end["time_s"]) >= 18 and travel > 8, end
    assert int(end["window_updates"]) >= 1, end

    # Check sustained support after settling. The sum should be close to the
    # full lunar weight, even after the contact height grid has been replaced.
    forces: dict[str, dict[str, float]] = {}
    with (out / "forces.csv").open() as f:
        for row in csv.DictReader(f):
            if float(row["time_s"]) >= 2:
                forces.setdefault(row["time_s"], {})[row["wheel"]] = float(row["fz"])
    wheels = {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"}
    assert len(forces) > 250 and all(set(w) == wheels for w in forces.values())
    assert all(mean(w[wheel] for w in forces.values()) > 1 for wheel in wheels)
    load = mean(sum(w.values()) for w in forces.values())
    assert abs(load / (120 * 1.62) - 1) < 0.1, load
    print(f"Scout traveled {travel:.2f} m, mean SCM load {load:.2f} N", end, flush=True)


def main() -> None:
    """Publish Scout velocity commands during a headless SCM drive."""
    # The live adapter adds the system Jetty bindings to the uv interpreter.
    from lunar_sim.live import Node  # isort: split
    from gz.msgs.twist_pb2 import Twist

    node = Node()
    drive = node.advertise("/scout/cmd_vel", Twist)
    command = Twist()
    command.linear.x = 0.9
    out = ROOT / "scout"
    # Flatten the drive corridor so this tests contact, control and streaming
    # independently of the randomly generated obstacles outside it.
    cmd = argv(
        out,
        "--robot",
        "examples/scout.urdf",
        "--soil",
        "scm",
        "--physics-only",
        "--clear-radius",
        "18",
        "--until",
        "18",
    )
    with subprocess.Popen(cmd) as child:
        deadline = time.monotonic() + 300
        try:
            while child.poll() is None:
                if time.monotonic() > deadline:
                    raise TimeoutError("Scout drive exceeded five minutes")
                drive.publish(command)
                time.sleep(0.1)
            if child.returncode:
                raise subprocess.CalledProcessError(child.returncode, cmd)
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    child.kill()
    verify(out)


if __name__ == "__main__":
    main()

import os
import time

# Ensure local src is importable if run directly
SRC_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if SRC_ROOT not in os.sys.path:
    os.sys.path.insert(0, SRC_ROOT)

from robot_sim.mock_localization import MockLocalization, MockDistance
from helpers import Pose


def run_profile_loop(duration_seconds: float = 10.0, step_ms: int = 20) -> None:
    sensors = [
        MockDistance(Pose(6.6, -2.7, 0)),
        MockDistance(Pose(4.25, 5, 90)),
        MockDistance(Pose(-3.75, -3.125, 180)),
        MockDistance(Pose(4.25, -5, 270)),
    ]
    loc = MockLocalization(sensors, Pose(72, 72, 45))

    previous_pose = Pose(loc.true_pose.x, loc.true_pose.y, loc.true_pose.heading)
    start = time.time()
    deadline = start + duration_seconds
    
    while time.time() < deadline:
        # For profiling stability, keep a simple straight motion
        loc.true_pose.x += 0.5
        loc.true_pose.y += 0.2
        loc.true_pose.heading = (loc.true_pose.heading + 0.5) % 360

        loc.localization_loop(loc.true_pose, previous_pose)
        previous_pose = Pose(loc.true_pose.x, loc.true_pose.y, loc.true_pose.heading)
        time.sleep(step_ms / 1000.0)


if __name__ == "__main__":
    run_profile_loop()



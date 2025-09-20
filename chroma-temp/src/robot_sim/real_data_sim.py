from render import Render
from helpers import Pose
from mcl import MCL, Lidar, DistanceSensor
from robot_sim.terminal_log import calculate_weight_diversity
from constants import field
import sys
import json
import select
import pygame
import math


class StreamStubDistance:
    def __init__(self):
        self._value = 9999

    def set_value(self, value):
        self._value = value

    def object_distance(self):
        return self._value


def build_lidar_with_offsets():
    # Reuse the same 4-sensor geometry as the simulator
    sensor_offsets = [
        Pose(6.6, -2.7, 0),
        Pose(4.25, 5, 90),
        Pose(-3.75, -3.125, 180),
        Pose(4.25, -5, 270),
    ]

    sensors = []
    for offset in sensor_offsets:
        stub = StreamStubDistance()
        sensors.append(DistanceSensor(stub, offset))
    return Lidar(sensors)


def process_distances(raw_distances):
    # Heuristic: if numbers look like mm, convert to inches
    # If any distance > 200, treat as mm and convert
    as_floats = []
    for d in raw_distances:
        try:
            as_floats.append(float(d))
        except Exception:
            as_floats.append(9999)

    if any(v > 200 for v in as_floats):
        as_floats = [v / 25.4 for v in as_floats]

    # Clamp invalid/out-of-range
    processed = []
    for v in as_floats:
        if v <= 0 or math.isnan(v) or math.isinf(v) or v > max(field.WIDTH, field.HEIGHT) * 2:
            processed.append(9999)
        else:
            processed.append(v)
    return processed


def parse_stream_line(line):
    line = line.strip()
    if not line:
        return None
    try:
        data = json.loads(line)
        # Expecting keys: distances, odom_gain:{x,y}, imu_heading
        distances = data.get("distances")
        odom_gain = data.get("odom_gain")
        imu_heading = data.get("imu_heading")
        if not isinstance(distances, list) or not isinstance(odom_gain, dict) or imu_heading is None:
            return None
        return {
            "distances": process_distances(distances),
            "odom_gain": Pose(float(odom_gain.get("x", 0)), float(odom_gain.get("y", 0)), 0),
            "imu_heading": float(imu_heading),
        }
    except Exception:
        return None


def main():
    # Visualization
    render = Render()

    # MCL with stubbed lidar
    lidar = build_lidar_with_offsets()
    starting_pose = Pose(24, 48, 0)
    mcl = MCL(lidar, starting_pose)

    running = True
    last_info = None

    while running:
        # Handle window events
        events = pygame.event.get()
        for event in events:
            if event.type == pygame.QUIT:
                running = False

        # Non-blocking read from stdin
        ready, _, _ = select.select([sys.stdin], [], [], 0.01)
        if ready:
            line = sys.stdin.readline()
            if line:
                info = parse_stream_line(line)
                if info:
                    last_info = info
                    # Feed distances into stub sensors
                    for sensor, dist in zip(lidar.distance_sensors, info["distances"]):
                        sensor.sensor.set_value(dist)  # type: ignore[attr-defined]

                    # Run one MCL step
                    mcl.update_particles(info["odom_gain"], info["imu_heading"])
                    mcl.resample(info["imu_heading"])

        # Render
        render.clear()
        render.render_field()
        render.render_weighted_particles(mcl.particles)
        render.render_average_pose(mcl.get_average_pose())

        # Draw distance rays using current values if we have any
        if last_info is not None:
            # Ensure sensor offsets are updated for the current heading
            lidar.update_sensor_offsets(Pose(0, 0, mcl.get_average_pose().heading))
            sensor_poses = lidar.get_sensor_poses(mcl.get_average_pose())
            for pose, dist in zip(sensor_poses, last_info["distances"]):
                if dist < 9999:
                    render.render_distance_ray(pose, dist, (255, 255, 255))

        render.flip()
        render.tick()


if __name__ == "__main__":
    """
    Usage:
      export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
      uvx dishpy terminal | python src/robot_sim/real_data_sim.py
    """
    main()


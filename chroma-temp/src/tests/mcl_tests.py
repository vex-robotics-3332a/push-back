from mcl import DistanceSensor, Particle
from helpers import Pose
import vex

'''
Before running tests, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

def create_lidar_stub(distance, x_off, y_off, angle_offset):
    distance_sensor = vex.Distance(vex.Ports.PORT1)
    distance_sensor.set_distance(distance)
    lidar = DistanceSensor(
        sensor=distance_sensor, 
        x_off=x_off,
        y_off=y_off,
        angle_offset=angle_offset)
    
    return lidar

def test_offset():
    lidar = create_lidar_stub(0, 1, 1)

    lidar.update_pose_offset(Pose(0, 0, 45))
    print(f"global_x: {lidar.global_x_off}")
    print(f"global_y: {lidar.global_y_off}")

test_offset()
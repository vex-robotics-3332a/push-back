import vex
from helpers import Pose
from hal.imu import Imu
from localization import Localization
from odom import TrackingWheels
from motion_control import MotionControl

'''
Before running tests, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

def create_testing_control_unit(robot_pose):
    #Heading doesnt really matter since err is represented as a vector
    odometry = TrackingWheels() #blank odom
    imu = Imu(vex.Inertial(vex.Ports.PORT1))

    localization = Localization(
        odometry, 
        imu)
    
    localization.set_pose(robot_pose)
    
    return MotionControl(localization)

def test_local_error():
    motion_control = create_testing_control_unit(Pose(0, 0, 0))
    #Testing global error in a standalone function doesn't localization pose to be set
    print(str(motion_control.get_local_error(Pose(0, 0, 45), Pose(10, 10, 0)))) 

test_local_error()
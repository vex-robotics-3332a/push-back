
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def interview_demo():

    chassis.initialize(Pose(22.670041666666663, 72.81240277777776, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.turn_to_heading(
            heading=301.20051460398065,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(36.91047222222222, 49.14520833333333),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

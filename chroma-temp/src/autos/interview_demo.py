
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def interview_demo():

    chassis.initialize(Pose(22.670041666666663, 72.81240277777776, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.move_to_pose(
            desired_pose=Pose(49.54634722222222, 94.47390277777777),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

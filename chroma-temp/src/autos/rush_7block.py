
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def rush_7block():

    chassis.initialize(Pose(24.435052777777784, 86.09009999999999, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(57.76969444444444, 97.28187499999999),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.extend(), Pose(39.18354229222946, 91.38920499537383))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(23.071180555555554, 116.13540277777777),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(11.778479873229351, 117.0),
            speed=100,
            reverse=False,
            timeout=1500,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    vex.wait(300)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(40.99368640548056, 117.0),
            speed=100,
            reverse=True,
            timeout=1500,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(21.66719444444444, 107.91205555555554),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(57.882960689855594, 107.37273098423923),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

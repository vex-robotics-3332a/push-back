
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def rush_7block_left():

    chassis.initialize(Pose(24.25, 85.64578349878066, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(45.13381944444444, 92.06706944444443),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: scraper.extend(), Pose(38.40692615963111, 89.71895540174741))]
        )
    chassis.turn_to_heading(
            heading=110.0,
            speed=100,
            min_speed=50,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(18.45808333333333, 113.32743055555554),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.turn_to_heading(
            heading=160.45927570579153,
            speed=100,
            min_speed=40,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
            angular_early_exit_range=2.0,
        )
    chassis.move_to_pose(
            desired_pose=Pose(4.2176527777777775, 116.7371111111111),
            speed=70,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    vex.wait(300)
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    #breakpoint
    chassis.move_to_pose(
            desired_pose=Pose(45.936581686652765, 116.93768055555554),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(38.621181192964364, 116.82613187027536))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(1300)
    intake.score_low_goal_match()
    scraper.retract()
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(26.96222777777776, 107.14989166666666),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            min_speed=30,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(43.52926388888889, 106.30749999999999),
            speed=70,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(59.87536598636919, 105.50522222222222),
            speed=40,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

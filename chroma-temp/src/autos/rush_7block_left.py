
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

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
            desired_pose=Pose(47.139513888888885, 92.06706944444443),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.extend(), Pose(40.77225794332685, 90.28083792750826))]
        )
    chassis.turn_to_heading(
            heading=140.0,
            speed=100,
            timeout=350,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(23.054355462131465, 115.09379325907472),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=60,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(3.415374999999999, 116.93768055555554),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    vex.wait(300)
    chassis.move_to_pose(
            desired_pose=Pose(45.936581686652765, 116.93768055555554),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(38.635369444444436, 116.93768055555554))]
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
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(43.47259136695075, 107.14989166666666),
            speed=70,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(59.74518297215081, 107.14989166666666),
            speed=40,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

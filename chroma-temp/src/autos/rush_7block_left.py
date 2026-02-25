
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
            desired_pose=Pose(48.94463888888888, 94.07276388888887),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.extend(), Pose(40.300145115331745, 91.12285318803002))]
        )
    chassis.turn_to_heading(
            heading=140.0,
            speed=100,
            timeout=350,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(19.059791666666666, 116.7371111111111),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=30,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=200,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(3.415374999999999, 116.93768055555554),
            speed=70,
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
    intake.stop_intake()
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
            desired_pose=Pose(27.08256944444444, 106.10693055555555),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    intake.score_low_goal()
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
            desired_pose=Pose(45.17200334128732, 106.10693055555555),
            speed=70,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(62.38970579968588, 105.9063611111111),
            speed=50,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

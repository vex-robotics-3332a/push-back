
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def rush_high_goal():

    chassis.initialize(Pose(24.25, 85.64578349878066, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(56.37782409878439, 96.61975575692448),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=20,
            events=[MotionEvent(lambda: scraper.extend(), Pose(40.300145115331745, 91.12285318803002))]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(64.18791666666667, 77.22493055555555),
            speed=30,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(57.10641599208746, 84.4184497647874))]
        )
    vex.wait(700)
    intake.keep_high_goal()
    chassis.move_to_pose(
            desired_pose=Pose(26.280291666666663, 117.13824999999999),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(41.421298253387675, 101.1961319536641))]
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
            desired_pose=Pose(7.824859259101235, 116.81998431746537),
            speed=50,
            reverse=False,
            timeout=600,
            in_motion_chain=True,
            min_speed=20,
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
            desired_pose=Pose(46.136847451295665, 116.81998431746537),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(37.71275, 116.81998431746537))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(1000)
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

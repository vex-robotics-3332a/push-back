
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
            desired_pose=Pose(56.76684722222222, 95.67731944444444),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.extend(), Pose(41.33642611917652, 90.91699250087326))]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(61.58051388888888, 79.23062499999999),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(55.651152900502886, 84.91395049462635))]
        )
    vex.wait(550)
    intake.actually_keep_high_goal()
    chassis.move_to_pose(
            desired_pose=Pose(25.67858333333333, 114.73141666666666),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=30,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(47.666178802184696, 92.98949265556782))]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(3.612654809174135, 116.39277526397501),
            speed=60,
            reverse=False,
            timeout=900,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    vex.wait(500)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(44.933249999999994, 116.93768055555554),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(33.633545220461315, 116.78866844914147))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(800)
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
            desired_pose=Pose(26.520974999999993, 105.54533611111111),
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
            desired_pose=Pose(43.32869444444444, 105.30465277777776),
            speed=70,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(61.01896492498562, 105.30465277777776),
            speed=40,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

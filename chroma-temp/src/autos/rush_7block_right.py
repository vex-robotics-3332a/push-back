
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def rush_7block_right():

    chassis.initialize(Pose(24.25, 54.954216501219335, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(48.94463888888888, 46.52723611111112),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.extend(), Pose(40.300145115331745, 49.47714681196997))]
        )
    chassis.turn_to_heading(
            heading=235.0,
            speed=100,
            timeout=300,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(19.460930555555553, 25.478013888888885),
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
            timeout=150,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(3.415374999999999, 23.66231944444445),
            speed=70,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    vex.wait(300)
    chassis.move_to_pose(
            desired_pose=Pose(45.936581686652765, 23.66231944444445),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(38.635369444444436, 23.66231944444445))]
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
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(26.966444913272834, 12.830620576370707),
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
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(48.213600657229556, 12.830620576370707),
            speed=70,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(61.31393645837689, 12.830620576370707),
            speed=50,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

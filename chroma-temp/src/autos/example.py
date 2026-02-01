import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def example():
    chassis.initialize(Pose(23.358317691031807, 86.0269340357106, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
        distance_sensor_90,
        90
    )

    intake.score_long_goal()

    chassis.move_to_pose(
        desired_pose=Pose(56.453714189010846, 97.24108663144833),
        speed=100,
        reverse=False,
        timeout=1000,
        in_motion_chain=False,
        min_speed=0,
        events=[MotionEvent(lambda: scraper.extend(), Pose(39.18354229222946, 91.38920499537383))]
    )

    chassis.move_to_pose(
        desired_pose=Pose(23.288019324331657, 117.0),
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
        desired_pose=Pose(34.21047779214705, 107.37273098423923),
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

    chassis.move_to_pose(
        desired_pose=Pose(57.882960689855594, 107.37273098423923),
        speed=100,
        reverse=True,
        timeout=None,
        in_motion_chain=False,
        min_speed=0,
        events=[]
    )
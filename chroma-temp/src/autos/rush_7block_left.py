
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
            desired_pose=Pose(49.67577420756854, 92.45111719001285),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.extend(), Pose(38.53887212648876, 89.4702704976134))]
        )
    chassis.turn_to_point(
            point=Pose(24.9, 114.2),
            speed=100,
            min_speed=40,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(24.983455841599067, 114.2683025955612, 0), Pose(18.556688047716598, 116.80518461946218, 0), Pose(7.901783547332512, 116.46693368294206, 0), 80, 0.1)])
    chassis.follow(path,
        look_ahead=4.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=False,
        in_motion_chain=False,
        events=[]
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
            desired_pose=Pose(46.217464154458874, 117.32960476980989),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(40.44277925761328, 117.24814097103997))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(1400)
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
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(35.12253813960267, 117.10823370911527, 0), Pose(34.937148242783415, 105.6634640030811, 0), Pose(22.041950550637736, 105.97393659913014, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=6.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=False,
        in_motion_chain=False,
        events=[]
    )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=4.0,
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(57.330849638905, 105.37073588025598),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

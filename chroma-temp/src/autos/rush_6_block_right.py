
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def rush_6_block_right():

    chassis.initialize(Pose(24.63562222222221, 55.07149444444444, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    intake.score_long_goal_volts()
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(51.22825421631768, 49.731338783244965, 0), Pose(56.96724943329037, 43.45616292750012, 0), Pose(62.8, 29.0, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=10.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=False,
        in_motion_chain=False,
        events=[MotionEvent(lambda: scraper.extend(), Pose(38.51151871422536, 51.77599732816168)), MotionEvent(lambda: scraper.extend(), Pose(60.69348501271449, 33.06776447819895)), MotionEvent(lambda: scraper.retract(), Pose(43.400792884600165, 50.206204909834014))]
    )
    chassis.turn_to_heading(
            heading=274.0,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(58.873582359134865, 40.3361464660677),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: scraper.retract(), Pose(59.93766760692198, 35.4807974990377))]
        )
    chassis.turn_to_heading(
            heading=10.684912400002702,
            speed=100,
            min_speed=30,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    #breakpoint why
    chassis.move_to_pose(
            desired_pose=Pose(37.403590064374136, 36.0129102238225),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=90,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(26.482860171999313, 23.298723567556717),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180.0,
            speed=100,
            min_speed=10,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=1.5,
        )
    vex.wait(150)
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.25900739422153, 23.21849578977892),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: hood.open(), Pose(42.85157310865085, 23.46175000000001))]
        )
    vex.wait(950)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(35.1, 23.491766290884726, 0), Pose(34.937148242783415, 12.1, 0), Pose(22.041950550637736, 12.4, 0), 100, 0.1)])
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
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(57.330849638905, 11.8),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

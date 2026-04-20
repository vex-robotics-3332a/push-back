
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def split_6_3_left():

    chassis.initialize(Pose(24.63562222222221, 85.52850555555555, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    intake.score_long_goal_volts()
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(55.87185067335576, 91.94354948325112, 0), Pose(57.87890091402028, 97.79583184986399, 0), Pose(62.3, 112.8, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=10.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=False,
        in_motion_chain=False,
        events=[MotionEvent(lambda: scraper.extend(), Pose(38.51151871422536, 88.82400267183831)), MotionEvent(lambda: scraper.extend(), Pose(61.223564337310464, 108.29915079664025)), MotionEvent(lambda: scraper.retract(), Pose(43.400792884600165, 90.39379509016598))]
    )
    chassis.turn_to_heading(
            heading=86.0,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(58.873582359134865, 100.26385353393229),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.retract(), Pose(60.30789477472043, 105.51153563357853))]
        )
    chassis.turn_to_heading(
            heading=349.3150875999973,
            speed=100,
            min_speed=50,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(43.230728257088835, 107.36154469178186),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=90,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(32.795927649522355, 117.06279453100049),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180.0,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
            angular_early_exit_range=3.0,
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
            desired_pose=Pose(46.47793406213827, 117.06279453100049),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: hood.open(), Pose(42.85157310865085, 117.13824999999999))]
        )
    vex.wait(950)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    scraper.extend()
    chassis.move_to_pose(
            desired_pose=Pose(21.961362802494673, 117.06279453100049),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.close(), Pose(39.98913814276576, 117.06279453100049))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(8.863574217928466, 116.8173388888889),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    vex.wait(350)
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(20.224998896421262, 116.80815907732342, 0), Pose(32.24670284494004, 111.04986390870519, 0), Pose(60.417041437317444, 80.99814994161856, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=6.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=True,
        in_motion_chain=False,
        events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(54.733342756289694, 86.95825731444967))]
    )
    intake_sorter.wait_until_opposite_color(900)
    intake.high_vel_keep_high_goal()
    scraper.retract()
    vex.wait(100)
    chassis.move_to_pose(
            desired_pose=Pose(36.09125144599262, 105.69983085731445),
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
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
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
            desired_pose=Pose(58.22887673602747, 106.68616069696947),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )

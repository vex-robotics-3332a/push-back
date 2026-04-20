
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def split_6_3_right():

    chassis.initialize(Pose(24.63562222222221, 55.07149444444444, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    intake.score_long_goal_volts()
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(55.87185067335576, 48.656450516748876, 0), Pose(57.87890091402028, 42.80416815013601, 0), Pose(62.7, 28.4, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=10.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=False,
        in_motion_chain=False,
        events=[MotionEvent(lambda: scraper.extend(), Pose(38.51151871422536, 51.77599732816168)), MotionEvent(lambda: scraper.extend(), Pose(61.223564337310464, 32.300849203359746)), MotionEvent(lambda: scraper.retract(), Pose(43.400792884600165, 50.206204909834014))]
    )
    chassis.turn_to_heading(
            heading=276.0,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(60.41446641922421, 41.41879357962987),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.retract(), Pose(60.53240027788301, 34.557547441076615))]
        )
    chassis.turn_to_heading(
            heading=9.0,
            speed=100,
            min_speed=30,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
            angular_early_exit_range=3.0,
        )
    chassis.move_to_pose(
            desired_pose=Pose(42.111690352247294, 34.52991919494675),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=90,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(32.795927649522355, 23.537205468999503),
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
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.47793406213827, 23.537205468999503),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: hood.open(), Pose(38.61240415384009, 23.537205468999503))]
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
    scraper.extend()
    chassis.move_to_pose(
            desired_pose=Pose(21.961362802494673, 23.537205468999503),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.close(), Pose(39.85881255811596, 23.537205468999503)), MotionEvent(lambda: intake.stop_intake(), Pose(34.21964843231647, 23.537205468999503))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(8.863574217928466, 23.782661111111096),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: intake.spin_first_stage(100), Pose(15.41246851021157, 23.6599332900553))]
        )
    vex.wait(350)
    chassis.move_to_pose(
            desired_pose=Pose(19.180133333333348, 23.512433333333362),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.turn_to_point(
            point=Pose(55.9906901110088, 63.15783271780835),
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=2.0,
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(58.714162004683146, 62.54012389254554),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_low_goal_match(), Pose(55.97115794293422, 56.77046271143065)), MotionEvent(lambda: intake_lift.up(), Pose(52.13326520629147, 53.49222199262293))]
        )
    vex.wait(800)
    chassis.move_to_pose(
            desired_pose=Pose(36.09125144599262, 34.90016914268554),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=0.0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(60.719483879586825, 33.470091550191455),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=29.335266974278227,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=vex.LEFT,
        )

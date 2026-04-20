
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def sawp():

    chassis.initialize(Pose(23.9135722222222, 72.85251666666666, 90.0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.drive_for_time(60, 150)
    chassis.move_to_pose(
            desired_pose=Pose(23.672888888888885, 24.876305555555554),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(23.9135722222222, 48.26109958325725))]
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
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.024471785662513, 23.669682499847827),
            speed=60,
            reverse=False,
            timeout=600,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    vex.wait(450)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(47.846985890962536, 23.277622890429825),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(37.519728705762375, 23.376805914972234))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(700)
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
            desired_pose=Pose(31.00257737862696, 23.4276222405685),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.close(), Pose(39.42478163479475, 23.35262256549916))]
        )
    chassis.turn_to_point(
            point=Pose(52.11177692894547, 49.148724139922734),
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(52.623023290217354, 46.63664410100227, 0), Pose(52.719141300761606, 49.61838996038511, 0), Pose(48.94463888888888, 93.06991666666666, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=6.0,
        look_ahead_scale=0.09,
        min_speed=40,
        reverse=False,
        in_motion_chain=True,
        events=[MotionEvent(lambda: scraper.extend(), Pose(42.334715946277164, 36.45487845441916)), MotionEvent(lambda: scraper.retract(), Pose(47.74527235866556, 45.453967630853356)), MotionEvent(lambda: scraper.extend(), Pose(48.93957450527104, 84.58257578309195))]
    )
    chassis.turn_to_point(
            point=Pose(23.24738787101436, 116.80922957936828),
            speed=100,
            min_speed=30,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(23.77810140066626, 116.59270064903609),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=20,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=3.0,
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
            desired_pose=Pose(45.16865900778831, 117.21503335925452),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: hood.open(), Pose(39.30295591899797, 117.0443777378523))]
        )
    vex.wait(900)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(17.820173277996975, 117.22369955324189),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.close(), Pose(33.248958751785466, 117.21881047641232))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.6441137595338216, 116.8092616565102),
            speed=60,
            reverse=False,
            timeout=400,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    vex.wait(350)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    path = Path([CubicBezierCurve(chassis.get_pose(), Pose(15.593198927222623, 117.01123037087913, 0), Pose(26.16946160457438, 110.59217328933826, 0), Pose(59.374249999999996, 80.6346111111111, 0), 100, 0.1)])
    chassis.follow(path,
        look_ahead=7.0,
        look_ahead_scale=0.09,
        min_speed=20,
        reverse=True,
        in_motion_chain=False,
        events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(50.94424932534035, 88.16350006779322))]
    )
    scraper.retract()
    intake_sorter.wait_until_opposite_color(900)
    intake.score_long_goal()

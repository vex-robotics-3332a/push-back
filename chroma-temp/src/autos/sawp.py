
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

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
            timeout=1000,
            lock_side=None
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
    chassis.turn_to_heading(
            heading=61.753505537336714,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(50.80193734141681, 50.71166508965066),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.extend(), Pose(46.90058078738354, 41.42335879436996))]
        )
    scraper.retract()
    chassis.turn_to_heading(
            heading=94.54585970220758,
            speed=100,
            timeout=150,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(49.23560739984732, 94.06439989280439),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: scraper.extend(), Pose(49.57723387102189, 84.60889411876028))]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(23.003879637781896, 117.4124571352883),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=150,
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
            desired_pose=Pose(46.94011050645167, 117.33881944444443),
            speed=100,
            reverse=True,
            timeout=700,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(36.47452376033058, 117.33881944444443))]
        )
    hood.open()
    vex.wait(1400)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(6.624486111111111, 116.7371111111111),
            speed=60,
            reverse=False,
            timeout=1000,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(27.55886347506491, 117.04955546741112))]
        )
    hood.close()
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
            desired_pose=Pose(20.66434722222222, 114.9319861111111),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=150,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(60.94976072132075, 80.86301946188415),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=10,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(48.32917291322572, 91.13885757050306))]
        )
    intake_sorter.wait_until_opposite_color(1300)
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(37.111041666666665, 106.90920833333332),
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
            desired_pose=Pose(59.775388888888884, 106.90920833333332),
            speed=60,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    

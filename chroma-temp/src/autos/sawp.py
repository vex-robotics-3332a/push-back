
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
            heading=70.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(47.74122222222222, 48.74406944444444),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    scraper.retract()
    chassis.turn_to_heading(
            heading=94.54585970220758,
            speed=100,
            timeout=200,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(48.18247499999999, 92.34786666666665),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: scraper.extend(), Pose(48.09972176048709, 84.17034199843727))]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(22.79038333333333, 117.29870555555553),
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
            events=[MotionEvent(lambda: hood.open(), Pose(36.10702497315692, 117.32082515464184))]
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
            events=[MotionEvent(lambda: hood.close(), Pose(28.046517911566564, 117.05683368132027))]
        )
    hood.close()
    vex.wait(400)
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
            desired_pose=Pose(62.18222222222221, 78.74925833333332),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=10,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(51.86787196199967, 87.73818967122774))]
        )
    intake_sorter.wait_until_opposite_alliance_high_goal(1300)

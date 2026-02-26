
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def skills():

    chassis.initialize(Pose(24.370062430952622, 70.11324207052337, 180.0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.clear_park_zone()
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=50,
            lock_side=None
        )
    chassis.drive_until_dist(25, -50, 1200)
    vex.wait(300)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.turn_to_heading(
            heading=311.84888683285305,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.69826111111111, 46.537805555555565),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=45,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    intake_lift.up()
    vex.wait(350)
    chassis.move_to_pose(
            desired_pose=Pose(60.17389830627843, 59.489287350780536),
            speed=40,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=45,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    intake.score_low_goal()
    vex.wait(3000)
    chassis.drive_for_time(30, 200)
    chassis.drive_for_time(-40, 400)
    chassis.turn_to_heading(
            heading=120.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    intake_lift.down()
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(48.543499999999995, 92.26763888888888),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    scraper.extend()
    chassis.turn_to_heading(
            heading=134.0451587461278,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(26.07972222222222, 113.72856944444443),
            speed=70,
            reverse=False,
            timeout=1000,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.960657924436958, 116.64314684021622),
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.turn_to_heading(
            heading=195.0,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(37.94026910514007, 128.57702874895148),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.move_to_pose(
            desired_pose=Pose(93.59299245664491, 130.77097738909976),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.retract(), Pose(79.43119444444443, 130.77097738909976))]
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
            desired_pose=Pose(117.44308449874676, 117.03311463525027),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(94.67254820543545, 117.03311463525027),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(100.21018888888887, 117.03311463525027))]
        )
    hood.open()
    scraper.extend()
    vex.wait(1700)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(132.83002353282149, 117.0),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(110.72044659805162, 117.01918585032293))]
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    vex.wait(1500)
    chassis.move_to_pose(
            desired_pose=Pose(94.58815943773473, 117.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(101.26368695076609, 117.0))]
        )
    hood.open()
    intake.score_long_goal()
    vex.wait(1200)
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(107.10977777777777, 111.72287499999999),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=270,
            speed=100,
            timeout=150,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(111.20139444444443, 71.00727777777777),
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.close(), Pose(109.15303236234473, 91.39048869278953)), MotionEvent(lambda: intake.score_long_goal(), Pose(109.34655894322354, 89.46470948110336))]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.clear_other_park_zone()
    chassis.drive_for_time(-50, 800)
    chassis.drive_until_dist(26, -50, 1200)
    vex.wait(400)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.turn_to_heading(
            heading=225,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(90.32095415322786, 43.25097029770998),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(97.30715113089767, 52.53770126334449))]
        )
    chassis.turn_to_heading(
            heading=315,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(79.12837270459987, 61.43700081977779),
            speed=35,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=10,
            events=[MotionEvent(lambda: intake.score_high_goal_skills(), Pose(84.46010926330013, 56.10526426107752))]
        )
    intake_sorter.wait_until_color_high_goal(vex.Color.BLUE, 4500)
    vex.wait(150)
    intake.keep_high_goal()
    chassis.move_to_pose(
            desired_pose=Pose(113.1268611111111, 25.27744444444444),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(96.11878746109804, 43.36661331071927))]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(132.38152777777776, 23.47231944444444),
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.turn_to_heading(
            heading=22.306205054907682,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(104.30180555555555, 11.438152777777777),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.93894444444444, 9.1),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.retract(), Pose(59.65076152887015, 9.930911802621948))]
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(23.086928281757373, 23.4276674991939),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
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
            distance_sensor_0,
            90
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.57791944444444, 23.392091666666623),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(37.51218055555555, 22.87061111111111))]
        )
    hood.open()
    scraper.extend()
    vex.wait(1200)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(8.42961111111111, 23.672888888888885),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(29.93958732857468, 23.514560988234557))]
        )
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.66496118586313, 23.378752318366526),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.open(), Pose(37.66417788596467, 23.447993466327016))]
        )
    vex.wait(1200)
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(23.47231944444444, 33.500791666666665),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=80,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(14.045555555555552, 43.93040277777777),
            speed=80,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=30,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.426763888888887, 56.96741666666666),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.turn_to_heading(
            heading=90,
            speed=100,
            timeout=40,
            lock_side=vex.RIGHT
        )
    park_zone_sense.park(60, 1200)

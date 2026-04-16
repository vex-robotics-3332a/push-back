
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
from path_planning import Path, CubicBezierCurve

def skills():

    chassis.initialize(Pose(24.370062430952622, 70.11324207052337, 180.0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.clear_park_zone()
    chassis.exit_park_zone()
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            min_speed=20,
            timeout=200,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=0.0,
        )
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.turn_to_heading(
            heading=280.0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.85871666666665, 46.69826111111112),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake_lift.up(), Pose(44.15223919894419, 49.402076593561276))]
        )
    chassis.turn_to_heading(
            heading=45,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=3.0,
        )
    intake.stop_intake()
    vex.wait(150)
    chassis.move_to_pose(
            desired_pose=Pose(61.222233850788264, 61.06177829523273),
            speed=100,
            reverse=False,
            timeout=2100,
            in_motion_chain=False,
            min_speed=20,
            events=[]
        )
    low_goal_thread = vex.Thread(intake.score_low_goal)
    chassis.turn_to_heading(
            heading=45.0,
            speed=100,
            min_speed=20,
            timeout=200,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=2.0,
        )
    vex.wait(3000)
    chassis.move_to_pose(
            desired_pose=Pose(51.19830782652278, 56.96802634826806),
            speed=30,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=80,
            events=[]
        )
    #breakpoint low goal breakpoint
    chassis.turn_to_heading(
            heading=97.03489028609211,
            speed=100,
            min_speed=15,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=3.0,
        )
    intake_lift.down()
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(48.543499999999995, 94.07276388888887),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: scraper.extend(), Pose(48.960202290268555, 88.24875321718542))]
        )
    chassis.turn_to_heading(
            heading=134.0451587461278,
            speed=100,
            min_speed=30,
            timeout=150,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(25.436768035119297, 116.57778752043625),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=True,
            min_speed=20,
            events=[MotionEvent(lambda: intake.eject_sequence(), Pose(27.082569444444456, 114.93198611111109))]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            min_speed=20,
            timeout=350,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.960657924436958, 116.64314684021622),
            speed=40,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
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
            min_speed=0,
            timeout=100,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(16.251819444444443, 118.74280555555555),
            speed=30,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=25,
            events=[MotionEvent(lambda: intake.spin_first_stage(-10), Pose(8.863131955697591, 116.8716899050849)), MotionEvent(lambda: intake.score_long_goal(), Pose(13.910601978424063, 118.14991424048804))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(36.389584417119245, 129.01232613455912),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: intake.stop_intake(), Pose(26.320701930781844, 123.87756584505733))]
        )
    chassis.turn_to_heading(
            heading=185.0,
            speed=100,
            min_speed=20,
            timeout=1000,
            in_motion_chain=True,
            lock_side=vex.LEFT,
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(94.87504166666666, 130.7769722222222),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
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
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(94.67254820543545, 117.03311463525027),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(104.17179739703005, 117.03311463525027))]
        )
    hood.open()
    scraper.extend()
    vex.wait(1600)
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
            min_speed=35,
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
    vex.wait(1200)
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(94.58815943773473, 117.0),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: hood.open(), Pose(100.52143350814117, 117.0))]
        )
    hood.open()
    intake.low_vel_long_goal()
    vex.wait(600)
    scraper.retract()
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.move_to_pose(
            desired_pose=Pose(110.40695589419859, 117.0),
            speed=100,
            reverse=False,
            timeout=3000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=90.0,
            speed=100,
            min_speed=10,
            timeout=500,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=2.0,
        )
    chassis.distance_reset(
            distance_sensor_0,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(110.40695589419859, 71.47190904744585),
            speed=80,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.close(), Pose(110.40695589419859, 87.20096328004273)), MotionEvent(lambda: intake.score_long_goal(), Pose(110.40695589419859, 92.59816003492365)), MotionEvent(lambda: chassis.distance_reset(distance_sensor_0, 90), Pose(110.40695589419859, 80.03290277777776))]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=3.0,
        )
    vex.wait(150)
    chassis.clear_other_park_zone()
    chassis.exit_park_zone()
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            min_speed=20,
            timeout=200,
            in_motion_chain=False,
            lock_side=None,
            angular_early_exit_range=0.0,
        )
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.turn_to_heading(
            heading=255.0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(87.85941376196992, 38.61001397887618),
            speed=75,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=15,
            events=[MotionEvent(lambda: scraper.extend(), Pose(97.66012448246438, 52.89405103291674)), MotionEvent(lambda: intake.spin_first_stage(-50), Pose(104.40209803182486, 62.720134338798424)), MotionEvent(lambda: intake.score_long_goal(), Pose(98.2208869707221, 53.711333818749765))]
        )
    chassis.turn_to_heading(
            heading=270.0,
            speed=100,
            min_speed=10,
            timeout=1000,
            in_motion_chain=True,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(85.71602318366543, 51.550604006838796),
            speed=60,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    intake.stop_intake()
    chassis.move_to_pose(
            desired_pose=Pose(79.27073888888887, 61.09914722222222),
            speed=30,
            reverse=True,
            timeout=600,
            in_motion_chain=False,
            min_speed=5,
            events=[MotionEvent(lambda: intake.score_high_goal_skills(), Pose(82.91110490075332, 57.02633640968086))]
        )
    intake_sorter.wait_until_color(vex.Color.BLUE, 3500)
    intake.stop_intake()
    intake.keep_high_goal()
    vex.wait(250)
    chassis.move_to_pose(
            desired_pose=Pose(113.1268611111111, 25.27744444444444),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(87.95978968559041, 51.90563731528564))]
        )
    descore.retract()
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(132.38152777777776, 23.271749999999997),
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=35,
            events=[]
        )
    vex.wait(1400)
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
            min_speed=0,
            timeout=100,
            in_motion_chain=False,
            lock_side=None,
        )
    chassis.move_to_pose(
            desired_pose=Pose(103.49952777777777, 11.438152777777777),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: intake.stop_intake(), Pose(117.94052777777776, 17.354951388888885))]
        )
    chassis.turn_to_heading(
            heading=5.0,
            speed=100,
            min_speed=10,
            timeout=1000,
            in_motion_chain=True,
            lock_side=vex.LEFT,
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(44.53211111111111, 9.432458333333333),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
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
            min_speed=0,
            timeout=1000,
            in_motion_chain=False,
            lock_side=None,
        )
    vex.wait(150)
    chassis.distance_reset(
            distance_sensor_0,
            90
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(46.10412506420518, 23.4276674991939),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(38.434799999999996, 23.4276674991939))]
        )
    hood.open()
    scraper.extend()
    vex.wait(1700)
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
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(30.19475644142446, 23.51268277184134))]
        )
    vex.wait(1200)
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
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.20087576874648, 23.672888888888885),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(37.87320555555555, 23.672888888888885))]
        )
    hood.open()
    intake.low_vel_long_goal()
    vex.wait(600)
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
            desired_pose=Pose(15.22751101038558, 37.25019719231919),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.525768209377734, 57.24059837827381),
            speed=80,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: chassis.distance_reset(distance_sensor_90,  180), Pose(12.812727754521902, 43.51793260092356))]
        )
    chassis.turn_to_heading(
            heading=90,
            speed=100,
            min_speed=40,
            timeout=60,
            in_motion_chain=True,
            lock_side=vex.RIGHT,
            angular_early_exit_range=5.0,
        )
    park_zone_sense.park(60, 1200)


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
    chassis.exit_park_zone()
    vex.wait(350)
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
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.782736275527576, 46.55050622249744),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    intake_lift.up()
    chassis.turn_to_heading(
            heading=45.0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    intake.stop_intake()
    vex.wait(150)
    chassis.move_to_pose(
            desired_pose=Pose(60.850736106695955, 60.70252260657879),
            speed=70,
            reverse=False,
            timeout=1350,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    low_goal_thread = vex.Thread(intake.score_low_goal)
    vex.wait(2500)
    chassis.drive_for_time(25,150)
    chassis.move_to_pose(
            desired_pose=Pose(56.68709779102142, 55.68295365665143),
            speed=30,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=80,
            events=[]
        )
    chassis.turn_to_heading(
            heading=100.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    intake_lift.down()
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(48.07053248083313, 92.87634651180537),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.turn_to_heading(
            heading=134.0451587461278,
            speed=100,
            timeout=150,
            lock_side=None
        )
    scraper.extend()
    chassis.move_to_pose(
            desired_pose=Pose(27.88484722222222, 113.52799999999999),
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
            timeout=1000,
            lock_side=None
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
    chassis.move_to_pose(
            desired_pose=Pose(94.67254820543545, 117.03311463525027),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(105.98658888888889, 117.03311463525027))]
        )
    hood.open()
    scraper.extend()
    vex.wait(2000)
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
    vex.wait(1000)
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(94.58815943773473, 117.0),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=30,
            events=[MotionEvent(lambda: hood.open(), Pose(101.41360555555558, 117.0))]
        )
    hood.open()
    intake.score_long_goal()
    vex.wait(1200)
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
            timeout=400,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_0,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(110.40695589419859, 71.00103913587769),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: hood.close(), Pose(110.40695589419859, 86.0499861111111)), MotionEvent(lambda: intake.score_long_goal(), Pose(110.04682230731594, 89.10885902843303)), MotionEvent(lambda: chassis.distance_reset(distance_sensor_0, 90), Pose(110.40695589419859, 76.37666585564578))]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    vex.wait(150)
    chassis.clear_other_park_zone()
    chassis.exit_park_zone()
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.turn_to_heading(
            heading=240.0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(87.74815742031437, 39.52638552305885),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(91.88608670012263, 45.27425829338319))]
        )
    chassis.turn_to_heading(
            heading=280.0,
            speed=100,
            timeout=150,
            lock_side=None
        )
    vex.wait(250)
    intake.stop_intake()
    chassis.move_to_pose(
            desired_pose=Pose(85.56737647303231, 51.49804816135322),
            speed=60,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(78.86169915854249, 61.3726532845883),
            speed=30,
            reverse=True,
            timeout=600,
            in_motion_chain=False,
            min_speed=10,
            events=[MotionEvent(lambda: intake.score_high_goal_skills(), Pose(81.3689896234902, 57.68048288785416))]
        )
    intake_sorter.wait_until_color(vex.Color.BLUE, 2800)
    intake.stop_intake()
    intake.keep_high_goal()
    vex.wait(350)
    descore.extend()
    vex.wait(250)
    chassis.move_to_pose(
            desired_pose=Pose(113.1268611111111, 25.27744444444444),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(87.55621820036974, 52.21377404118124))]
        )
    descore.retract()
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
            min_speed=50,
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
            timeout=1000,
            lock_side=None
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
    chassis.move_to_pose(
            desired_pose=Pose(46.10412506420518, 23.4276674991939),
            speed=100,
            reverse=True,
            timeout=900,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(35.586713888888895, 23.4276674991939))]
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
            min_speed=20,
            events=[MotionEvent(lambda: hood.close(), Pose(30.19475644142446, 23.51268277184134))]
        )
    vex.wait(1000)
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
            events=[MotionEvent(lambda: hood.open(), Pose(36.18842222222222, 23.672888888888885))]
        )
    hood.open()
    vex.wait(1200)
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
            events=[]
        )
    chassis.turn_to_heading(
            heading=90,
            speed=100,
            timeout=60,
            lock_side=vex.RIGHT
        )
    park_zone_sense.park(60, 1200)
    
    
    
    

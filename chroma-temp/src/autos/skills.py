
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent
#not used, this is potential 116 once completed
def skills():

    chassis.initialize(Pose(24.370062430952622, 70.11324207052337, 180.0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.clear_park_zone()
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.drive_for_time(-60, 600)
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
    chassis.move_to_pose(
            desired_pose=Pose(61.58051388888888, 59.494591666666665),
            speed=50,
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
    intake.score_low_goal()
    vex.wait(3000)
    chassis.move_to_pose(
            desired_pose=Pose(29.088263888888886, 23.47231944444444),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(33.62013896794524, 31.05958127373345)), MotionEvent(lambda: intake.score_long_goal(), Pose(42.88241124077578, 41.23774320852765)), MotionEvent(lambda: intake_lift.down(), Pose(42.93900006199023, 41.29992775342699))]
        )
    chassis.turn_to_heading(
            heading=180.0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(5.547882633321496, 23.472319444444445),
            speed=60,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    vex.wait(1000)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(40.12990230008817, 10.152498793113649),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(99.28768779324704, 10.152498793113649),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.retract(), Pose(79.23062499999999, 10.152498793113649))]
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(117.53704198566486, 23.127283150189555),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=50,
            events=[]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(96.0, 23.183573224556625),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    scraper.extend()
    hood.open()
    vex.wait(1500)
    chassis.move_to_pose(
            desired_pose=Pose(132.90842034668424, 23.12728315018956),
            speed=60,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    vex.wait(1000)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(96.0, 23.2),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )

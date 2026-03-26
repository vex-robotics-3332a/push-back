
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def rush_low_goal_elim():

    chassis.initialize(Pose(24.25, 54.954216501219335, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.29712222222222, 47.62088055555556),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[MotionEvent(lambda: scraper.extend(), Pose(40.30278240437866, 49.61472388865089))]
        )
    chassis.turn_to_heading(
            heading=235.0,
            speed=100,
            timeout=300,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(24.27459722222222, 23.672888888888885),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=150,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(46.140346530258526, 23.672888888888885),
            speed=100,
            reverse=True,
            timeout=800,
            in_motion_chain=False,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(38.11388888888889, 23.672888888888885))]
        )
    vex.wait(900)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    intake.stop_intake()
    intake.spin_first_stage(100)
    chassis.move_to_pose(
            desired_pose=Pose(9.226984472824917, 23.672888888888888),
            speed=60,
            reverse=False,
            timeout=1000,
            in_motion_chain=True,
            min_speed=25,
            events=[MotionEvent(lambda: hood.close(), Pose(27.68366550154172, 23.672888888888885))]
        )
    vex.wait(300)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(21.867763888888888, 25.879152777777776),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    intake_lift.up()
    scraper.retract()
    chassis.turn_to_heading(
            heading=41.001957900796626,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(59.69516111111111, 61.1392611111111),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_low_goal_match(), Pose(56.30904354594935, 57.982954282079085))]
        )
    vex.wait(660)
    intake_lift.down()
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(20.864916666666666, 12.240430555555553),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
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
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(43.544237243944636, 12.3),
            speed=60,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(58.37232517051224, 11.95695283208381),
            speed=40,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )

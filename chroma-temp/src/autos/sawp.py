
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def sawp():

    chassis.initialize(Pose(24.274362330824488, 73.11989805058599, 90.0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(24.274362330824488, 80.50857663696209),
            speed=100,
            reverse=False,
            timeout=500,
            in_motion_chain=True,
            min_speed=100,
            events=[]
        )
    chassis.distance_reset(
            distance_sensor_90,
            180
        )
    chassis.move_to_pose(
            desired_pose=Pose(24.074027777777797, 23.5),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(24.174195054301144, 52.004288318481045))]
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
    chassis.move_to_pose(
            desired_pose=Pose(7.0, 23.5),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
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
            desired_pose=Pose(44.53252020874647, 23.5),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.retract(), Pose(32.297374999999995, 23.5))]
        )
    hood.open()
    vex.wait(1000)
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.turn_to_heading(
            heading=58.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    scraper.retract()
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(50.39170858348644, 51.29764678708281),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=60,
            events=[]
        )
    chassis.turn_to_heading(
            heading=93.79032113510578,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.move_to_pose(
            desired_pose=Pose(47.94637284250348, 96.49237293290459),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.retract(), Pose(50.16531921521812, 55.481777959638876)), MotionEvent(lambda: scraper.extend(), Pose(48.72453914149525, 82.11029353602642))]
        )
    chassis.move_to_pose(
            desired_pose=Pose(59.0579200647257, 82.17171459957126),
            speed=50,
            reverse=True,
            timeout=500,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    intake.high_vel_high_goal()
    vex.wait(600, vex.MSEC)
    chassis.move_to_pose(
            desired_pose=Pose(28.336702323238878, 115.27911964098773),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(57.696642974813635, 83.6387251968907))]
        )
    hood.open()
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.move_to_pose(
            desired_pose=Pose(8.0, 117.08015217628083),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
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
            desired_pose=Pose(44.79466550188118, 117.08015217628083),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )


import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def rush_low_goal():

    chassis.initialize(Pose(24.25, 54.954216501219335, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.spin_first_stage(100)
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(48.444918201641435, 46.878049650384284),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[MotionEvent(lambda: scraper.extend(), Pose(41.93860096613557, 49.04983230079409))]
        )
    chassis.turn_to_heading(
            heading=45,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(61.45925482884017, 60.147569348704565),
            speed=100,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake_lift.up(), Pose(55.72853091533664, 54.30447829964214)), MotionEvent(lambda: intake.score_low_goal_match(), Pose(56.88766963470768, 55.48634522919692))]
        )
    vex.wait(750)
    intake_lift.down()
    vex.wait(175)
    chassis.move_to_pose(
            desired_pose=Pose(24.70192078730564, 24.559889293756154),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake_lift.score_long_goal(), Pose(58.44449090380755, 57.22873813303399))]
        )
    intake.score_long_goal()
    scraper.extend()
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
            desired_pose=Pose(4.2176527777777775, 23.47231944444444),
            speed=60,
            reverse=False,
            timeout=900,
            in_motion_chain=True,
            min_speed=20,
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
    vex.wait(300)
    chassis.move_to_pose(
            desired_pose=Pose(46.349173077011336, 23.47231944444444),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=True,
            min_speed=60,
            events=[MotionEvent(lambda: hood.open(), Pose(36.77391216300911, 23.47231944444444))]
        )
    hood.open()
    intake_sorter.wait_until_opposite_color(800)
    intake.score_low_goal_match()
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
            desired_pose=Pose(27.08256944444444, 11.5),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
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
    intake.spin_first_stage(100)

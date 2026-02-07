
import vex
from main import *
from helpers import Pose
from motion_control import MotionEvent

def skills_96():

    chassis.initialize(Pose(24.876305555555554, 84.2448611111111, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(54.77075012109209, 96.93661055205051),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(39.79018199945807, 90.4747082332476))]
        )
    chassis.turn_to_heading(
            heading=135,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(66.90168109655313, 73.62824644445237),
            speed=60,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(58.51742178932979, 82.01250575167572))]
        )
    intake_sorter.wait_until_color(vex.Color.BLUE,  800)
    vex.wait(200)
    intake.stop_intake()
    intake.keep_high_goal()
    chassis.move_to_pose(
            desired_pose=Pose(27.31166940614848, 115.27553343740918),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(37.54086941316156, 104.1275605438332))]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.move_to_pose(
            desired_pose=Pose(7.440553403040347, 116.58960928196552),
            speed=60,
            reverse=False,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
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
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(34.50363888888889, 129.774125),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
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
            distance_sensor_270,
            90
        )
    chassis.distance_reset(
            distance_sensor_270,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(94.27467942182952, 129.774125),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(119.0, 117.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=10,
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
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(90.0, 117.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    scraper.extend()
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(132.0, 116.8669532718069),
            speed=80,
            reverse=False,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(96.0, 117.0),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    vex.wait(1500)
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(112.32458333333332, 112.52515277777776),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    scraper.retract()
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(132.1809583333333, 90.86365277777777),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=30,
            events=[]
        )
    chassis.turn_to_heading(
            heading=270,
            speed=100,
            timeout=150,
            lock_side=vex.RIGHT
        )
    descore.extend()
    chassis.drive_for_time(50, 2000)
    descore.retract()
    vex.wait(100)
    chassis.distance_reset(
            distance_sensor_0,
            270
        )
    chassis.distance_reset(
            distance_sensor_90,
            0
        )
    chassis.move_to_pose(
            desired_pose=Pose(126.87011199817269, 35.11176846845756),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=98.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(115.46183439604896, 55.64405457791172),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=225,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(89.87649552519935, 42.69520147894693),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(100.92188719539315, 54.12968224905127))]
        )
    chassis.turn_to_heading(
            heading=315,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(78.07089847472734, 62.32476939729485),
            speed=40,
            reverse=True,
            timeout=900,
            in_motion_chain=True,
            min_speed=20,
            events=[MotionEvent(lambda: intake.score_high_goal_skills(), Pose(85.69466619757097, 54.69362256892083))]
        )
    intake_sorter.wait_until_color(vex.Color.BLUE, 2000)
    intake.stop_intake()
    intake.keep_high_goal()
    chassis.drive_for_time(50, 300)
    chassis.move_to_pose(
            desired_pose=Pose(115.31594528773186, 25.054047932422222),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(94.29318778129378, 46.09129735191911))]
        )
    chassis.turn_to_heading(
            heading=0,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.move_to_pose(
            desired_pose=Pose(133.18395254208502, 23.368510776237617),
            speed=60,
            reverse=False,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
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
    chassis.move_to_pose(
            desired_pose=Pose(105.18391615518935, 10.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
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
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(46.73814823238931, 10.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(21.735278628915523, 23.166575315286465),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=10,
            events=[]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    vex.wait(200)
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(45.89598333333332, 23.2),
            speed=100,
            reverse=True,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    vex.wait(1500)
    hood.close()
    scraper.extend()
    chassis.move_to_pose(
            desired_pose=Pose(7.426620503281917, 23.16657531528647),
            speed=60,
            reverse=False,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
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
            desired_pose=Pose(46.0, 23.2),
            speed=100,
            reverse=True,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    scraper.retract()
    vex.wait(2000)
    hood.close()
    chassis.turn_to_heading(
            heading=67.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    chassis.move_to_pose(
            desired_pose=Pose(48.21733785579427, 52.30195798557392),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(44.45972622420055, 41.74932990783226))]
        )
    vex.wait(400)
    chassis.turn_to_heading(
            heading=32.0,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(53.78972961445703, 53.30210568674693),
            speed=50,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    intake_lift.up()
    intake.score_low_goal()
    vex.wait(1500)
    chassis.move_to_pose(
            desired_pose=Pose(61.37994444444444, 60.17652777777777),
            speed=40,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=0,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(16.05125, 33.09965277777778),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    chassis.turn_to_heading(
            heading=113.7998213271787,
            speed=100,
            timeout=200,
            lock_side=None
        )
    intake_lift.down()
    chassis.move_to_pose(
            desired_pose=Pose(8.229041666666665, 52.354319444444435),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    chassis.turn_to_heading(
            heading=90,
            speed=100,
            timeout=150,
            lock_side=vex.RIGHT
        )
    chassis.drive_for_time(50, 800

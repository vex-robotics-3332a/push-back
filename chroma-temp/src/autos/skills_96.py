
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
            desired_pose=Pose(56.93164865377866, 98.02134110394712),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(39.79018199945807, 90.4747082332476))]
        )
    chassis.turn_to_heading(
            heading=135.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(65.50132635820925, 75.19699969735507),
            speed=35,
            reverse=True,
            timeout=900,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.high_vel_high_goal(), Pose(55.87026762532027, 85.12827832206438))]
        )
    intake_sorter.wait_until_color(vex.Color.BLUE,  800)
    vex.wait(200)
    intake.stop_intake()
    intake.keep_high_goal()
    chassis.move_to_pose(
            desired_pose=Pose(27.55281172612337, 115.33198069487865),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(32.59568102055239, 109.98731681306086))]
        )
    chassis.turn_to_heading(
            heading=180,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    chassis.move_to_pose(
            desired_pose=Pose(8.48997630087798, 117.13590953999591),
            speed=60,
            reverse=False,
            timeout=1000,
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
            distance_sensor_0,
            180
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
            desired_pose=Pose(90.72585252084332, 130.670300409919),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[MotionEvent(lambda: scraper.retract(), Pose(77.02634516229648, 130.4519318891933))]
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(111.05765509420597, 117.02192222415826),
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
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(91.14444959546141, 117.02192222415826),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    scraper.extend()
    vex.wait(1700)
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    chassis.move_to_pose(
            desired_pose=Pose(128.57070833333333, 116.93768055555554),
            speed=80,
            reverse=False,
            timeout=1200,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(109.85757896439736, 116.9798013898569))]
        )
    hood.close()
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
            desired_pose=Pose(95.91738678406588, 116.93768055555554),
            speed=100,
            reverse=True,
            timeout=1000,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    intake.low_vel_long_goal()
    vex.wait(1700)
    chassis.distance_reset(
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_90,
            90
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(122.75419444444444, 112.12401388888888),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    intake.score_long_goal()
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(131.17811111111106, 89.58000833333332),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=20,
            events=[]
        )
    chassis.turn_to_heading(
            heading=273.68765842553785,
            speed=100,
            timeout=100,
            lock_side=None
        )
    chassis.drive_for_time(45, 1300)
    chassis.drive_for_time(55,  800)
    chassis.drive_for_time(20, 350)
    chassis.turn_to_heading(
            heading=270,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    chassis.distance_reset(
            distance_sensor_0,
            270
        )
    chassis.distance_reset(
            distance_sensor_90,
            0
        )
    chassis.move_to_pose(
            desired_pose=Pose(121.35020833333331, 49.34577777777777),
            speed=50,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    chassis.move_to_pose(
            desired_pose=Pose(105.9063611111111, 58.371402777777774),
            speed=50,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=10,
            events=[]
        )
    chassis.turn_to_heading(
            heading=225,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    scraper.retract()
    vex.wait(200)
    chassis.move_to_pose(
            desired_pose=Pose(89.87649552519935, 42.69520147894693),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(101.51722957639178, 54.15179114124235))]
        )
    chassis.turn_to_heading(
            heading=315,
            speed=90,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    vex.wait(250)
    intake.stop_intake()
    chassis.move_to_pose(
            desired_pose=Pose(80.11313055555553, 60.65789444444443),
            speed=30,
            reverse=True,
            timeout=900,
            in_motion_chain=True,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_high_goal_skills(), Pose(84.92479891406998, 55.701308214198924))]
        )
    intake_sorter.wait_until_color_high_goal(vex.Color.BLUE, 4500)
    intake.keep_high_goal()
    chassis.drive_for_time(30, 300)
    chassis.move_to_pose(
            desired_pose=Pose(115.31594528773186, 25.054047932422222),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: intake.score_long_goal(), Pose(93.45620877161178, 46.92885332811164))]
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
            desired_pose=Pose(132.66234593731218, 23.368510776237617),
            speed=80,
            reverse=False,
            timeout=1200,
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
    chassis.move_to_pose(
            desired_pose=Pose(105.18431111111111, 9.2),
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
            distance_sensor_0,
            0
        )
    chassis.distance_reset(
            distance_sensor_270,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(50.18816944444443, 9.0),
            speed=100,
            reverse=True,
            timeout=None,
            in_motion_chain=True,
            min_speed=40,
            events=[]
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(29.05724898401747, 23.14308472193763),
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
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.move_to_pose(
            desired_pose=Pose(49.153967195821046, 23.14308472193763),
            speed=100,
            reverse=True,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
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
            desired_pose=Pose(10.7, 23.16657531528647),
            speed=60,
            reverse=False,
            timeout=1200,
            in_motion_chain=True,
            min_speed=30,
            events=[MotionEvent(lambda: hood.close(), Pose(29.92698359791052, 23.15483001861205))]
        )
    hood.close()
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
            desired_pose=Pose(45.85367800739587, 23.16657531528647),
            speed=100,
            reverse=True,
            timeout=1200,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    hood.open()
    intake.low_vel_long_goal()
    scraper.retract()
    vex.wait(1700)
    chassis.distance_reset(
            distance_sensor_0,
            180
        )
    chassis.distance_reset(
            distance_sensor_90,
            270
        )
    chassis.turn_to_heading(
            heading=67.0,
            speed=100,
            timeout=1000,
            lock_side=vex.RIGHT
        )
    intake.score_long_goal()
    hood.close()
    chassis.move_to_pose(
            desired_pose=Pose(52.31579208865387, 60.34632473156227),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[MotionEvent(lambda: scraper.extend(), Pose(45.01731765492995, 41.747860972659225))]
        )
    vex.wait(400)
    chassis.turn_to_heading(
            heading=10.0,
            speed=100,
            timeout=1000,
            lock_side=vex.LEFT
        )
    scraper.retract()
    chassis.move_to_pose(
            desired_pose=Pose(61.80701577491443, 60.076612173347904),
            speed=60,
            reverse=False,
            timeout=None,
            in_motion_chain=False,
            min_speed=0,
            events=[]
        )
    intake.score_low_goal()
    chassis.turn_to_heading(
            heading=45,
            speed=100,
            timeout=1000,
            lock_side=None
        )
    vex.wait(300)
    intake_lift.up()
    chassis.shake()
    vex.wait(1300)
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
    intake.score_long_goal()
    chassis.move_to_pose(
            desired_pose=Pose(7.575226861112322, 48.836983976356),
            speed=100,
            reverse=False,
            timeout=None,
            in_motion_chain=True,
            min_speed=50,
            events=[]
        )
    scraper.extend()
    chassis.turn_to_heading(
            heading=95.0,
            speed=100,
            timeout=200,
            lock_side=vex.RIGHT
        )
    park_zone_sense.park(60, 1200)
    scraper.retract()
    chassis.drive_for_time(50,300)

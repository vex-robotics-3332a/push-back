# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       {file}                                                       #
# 	Author:       {author}                                                     #
# 	Created:      {date}                                                       #
# 	Description:  {description}                                                #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
import vex
from odom import Odometry, TrackingWheel, DriveTracker
from localization import Localization
from helpers import Pose
from lidar import DistanceSensor
from hal.imu import Imu
from motion_control import MotionControl, PID
from hal.drivetrain import DriveWrapper
from chassis import Chassis
import math
from helpers import angle_difference
from gui import GUI, InfoBox, Button

#subsystems
from subsystems.parkZoneSense import ParkZoneSense
from subsystems.intake import Intake, IntakeSorter
from subsystems.blocker import Hood
from subsystems.scraper import Scraper
from subsystems.descore import Descore

# configuration
brain=vex.Brain()
controller=vex.Controller()
gui = GUI(brain)
#Drivewrapper setup

left_motor_a = vex.Motor(vex.Ports.PORT12, vex.GearSetting.RATIO_6_1, False)
left_motor_b = vex.Motor(vex.Ports.PORT13, vex.GearSetting.RATIO_6_1, True)
left_motor_c = vex.Motor(vex.Ports.PORT14, vex.GearSetting.RATIO_6_1, True)

right_motor_a = vex.Motor(vex.Ports.PORT17, vex.GearSetting.RATIO_6_1, False)
right_motor_b = vex.Motor(vex.Ports.PORT18, vex.GearSetting.RATIO_6_1, False)
right_motor_c = vex.Motor(vex.Ports.PORT19, vex.GearSetting.RATIO_6_1, True) 

drivetrain = DriveWrapper(
                        left_motor_group=(left_motor_a, left_motor_b, left_motor_c),
                        right_motor_group=(right_motor_a, right_motor_b, right_motor_c),
                        wheel_diameter=2.75,
                        gear_ratio=36/48,
                        linear_axis_joystick=controller.axis3,
                        angular_axis_joystick=controller.axis1,
                        brake_mode=vex.BrakeType.HOLD)

#Localization setup configuration
imu = Imu(vex.Inertial(vex.Ports.PORT11))

# Distance sensors (hardware) and offsets aligned to simulator
distance_sensor_0 = DistanceSensor(vex.Distance(vex.Ports.PORT7), Pose(4.625, 4, 0))
distance_sensor_90 = DistanceSensor(vex.Distance(vex.Ports.PORT8), Pose(-4.875, 4.25, 90))
# distance_sensor_180 = DistanceSensor(vex.Distance(vex.Ports.PORT9), Pose(-3.75, -3.125, 180))
distance_sensor_270 = DistanceSensor(vex.Distance(vex.Ports.PORT10), Pose(-4.25, -4.25, 270))

#Odometry
driveTracker = TrackingWheel(
    encoder=drivetrain,
    wheel_diameter=3.27,
    offset=0,
    gear_ratio=36/48)

odometry = Odometry(
    linear_tracker=driveTracker)


localization = Localization(odometry=odometry, imu=imu)
run_opcontrol = True

#motion control
linear_pid = PID(4.4, 0, 0.1, 10)
angular_pid = PID(1.5, 0, 5)

motion_control = MotionControl(
    #motion control supports a seperate lateral pid depending on the controller but angular delta does not need a seperate one
    localization=localization, 
    linear_pid=linear_pid,
    angular_pid=angular_pid)

#Chassis
chassis = Chassis(
    drive_wrapper=drivetrain,
    localization=localization,
    motion_control=motion_control)

'''
- - - - -
SUBSYSTEMS:
- - - - -
'''

#Intake
intake = Intake(
    first_stage=vex.Motor(vex.Ports.PORT2, vex.GearSetting.RATIO_6_1, False),
    second_stage=vex.Motor(vex.Ports.PORT3, vex.GearSetting.RATIO_6_1, True),
    scoring_stage=vex.Motor(vex.Ports.PORT4, vex.GearSetting.RATIO_6_1, False))

intake_sorter = IntakeSorter(
    intake=intake,
    sorter=vex.Optical(vex.Ports.PORT1),
    alliance_color=vex.Color.RED)

#Blocker
hood = Hood(
    hood=vex.DigitalOut(brain.three_wire_port.c))

#Scraper
scraper = Scraper(
    piston=vex.DigitalOut(brain.three_wire_port.a))

#Descore
descore = Descore(
    descore=vex.DigitalOut(brain.three_wire_port.b))

#park cross thing
park_zone_sensor = vex.Optical(vex.Ports.PORT9)
park_zone_sense = ParkZoneSense(park_zone_sensor, chassis)

#state variables
SELECTED_AUTO_MACRO = None
ALLIANCE_COLOR = vex.Color.RED

# chassis.initialize(Pose(24, 48, 0))

def toggle_alliance_color():
    global ALLIANCE_COLOR
    if ALLIANCE_COLOR == vex.Color.RED:
        ALLIANCE_COLOR = vex.Color.BLUE
    elif ALLIANCE_COLOR == vex.Color.BLUE:
        ALLIANCE_COLOR = vex.Color.RED 
    intake_sorter.set_alliance_color(ALLIANCE_COLOR)

def get_alliance_color_string():
    if ALLIANCE_COLOR == vex.Color.RED:
        return "Red"
    elif ALLIANCE_COLOR == vex.Color.BLUE:
        return "Blue"
    else:
        return "Unknown"

def localization_log():
    while True:
        print(chassis.localization.pose)
        vex.wait(100, vex.MSEC)

def op_control():
    global run_opcontrol
    chassis.set_brake_mode(vex.BrakeType.COAST)
    run_opcontrol = True
    while True:
        if run_opcontrol:
            chassis.op_control()
        vex.wait(20, vex.MSEC)
    
def log_robot_local_error():
    while True:
        pose = chassis.localization.pose
        local_err = chassis.motion_control.get_local_error(pose, Pose(24, 0, 0))
        print("Robot pose: " + str(pose))
        print("Lin: " + str(local_err.x) + ", Horz: " + str(local_err.y))
        vex.wait(500, vex.MSEC)
 
def log_distance_to_pt():
    while True:
        pose = chassis.localization.pose
        distance = chassis.motion_control.get_signed_distance(pose, Pose(48, 0, 0))
        print("Distance: " + str(distance))
        vex.wait(100, vex.MSEC)
# localization_logger = vex.Thread(localization_log)
# mcl_logger = vex.Thread(log_mcl_info)
# err_logging = vex.Thread(log_distance_to_pt)


# chassis.initialize(Pose(15.5, 55.5, 270))
# chassis.start_localization()
# chassis.set_brake_mode(vex.BrakeType.HOLD)

class AutoMacros:
    def sawp(self):
        #pleasepleaseplease no need to run this
        chassis.initialize(Pose(24.5, 73.5, 270))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        color_sort_thread = vex.Thread(intake_sorter.sort)
        
        chassis.move_to_pose(Pose(24.5, 83.5), 100, reverse=True, timeout=1000)
        chassis.distance_reset(distance_sensor_270, 180)
        chassis.move_to_pose(Pose(24.5, 23.5), 100)
        chassis.distance_reset(distance_sensor_0, 0)
        intake.score_long_goal()
        scraper.extend()
        chassis.turn_to_heading(180, 100, timeout=300)
        chassis.move_to_pose(Pose(9, 24.5), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.distance_reset(distance_sensor_0, 180)
        vex.wait(250, vex.MSEC)
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
        hood.open()
        vex.wait(900, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 270)
        hood.close()
        intake.score_low_goal()
        vex.wait(200, vex.MSEC)
        intake.score_long_goal()
        scraper.retract()
        chassis.move_to_arced_pose(Pose(46, 49), 60, in_motion_chain=True)
        chassis.move_to_pose(Pose(47, 95), 70)
        scraper.extend()
        chassis.move_to_pose(Pose(81, 59.25), 60, reverse=True, timeout=800)
        intake.high_vel_high_goal()
        hood.open()
        vex.wait(600, vex.MSEC)
        intake.score_long_goal()
        hood.close()
        chassis.move_to_arced_pose(Pose(25, 114), 100)
        chassis.move_to_pose(Pose(9, 117), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        vex.wait(250, vex.MSEC)
        chassis.move_to_pose(Pose(50, 117), 100, reverse=True, timeout=1000)
        hood.open()
        


    def left_8(self):
        chassis.initialize(Pose(21.5, 86.5, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        color_sort_thread = vex.Thread(intake_sorter.sort)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(57.7, 98.1), 50)
        chassis.move_to_pose(Pose(63, 110), 60, timeout=1000)
        scraper.extend()
        vex.wait(500, vex.MSEC)
        chassis.move_to_pose(Pose(56, 88), 50, reverse=True)
        chassis.turn_to_heading(140, 100)
        chassis.move_to_pose(Pose(22, 117), 100)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(50, 116.5), 100, reverse=True, timeout=1000)
        chassis.distance_reset(distance_sensor_270, 90)
        hood.open()
        vex.wait(1500, vex.MSEC)
        chassis.drive_for_time(50, 300)
        hood.close()
        chassis.move_to_pose(Pose(9, 117), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_0, 180)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(50, 117), 100, reverse=True, timeout=1000)
        hood.open()
    
    def right_8(self):
        chassis.initialize(Pose(21.5, 54.75, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        color_sort_thread = vex.Thread(intake_sorter.sort)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(56.7, 43.5), 50)
        chassis.move_to_pose(Pose(64, 29.2), 60, timeout=1000)
        vex.wait(500, vex.MSEC)
        chassis.move_to_pose(Pose(56, 51), 50, reverse=True)
        chassis.turn_to_heading(220, 100)
        chassis.move_to_pose(Pose(22, 23.5), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 270)
        hood.open()
        vex.wait(1500, vex.MSEC)
        chassis.drive_for_time(50, 300)
        hood.close()
        chassis.move_to_pose(Pose(9, 23.5), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.distance_reset(distance_sensor_0, 180)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
        hood.open()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(45, 23.5), 100, timeout=1000)
        hood.close()
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
    
    def left_7_1(self):
        chassis.initialize(Pose(21.5, 86.5, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        color_sort_thread = vex.Thread(intake_sorter.sort)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(57.7, 98.1), 50)
        chassis.move_to_pose(Pose(62, 109), 60, timeout=1000)
        # scraper.extend()
        # vex.wait(500, vex.MSEC)
        chassis.move_to_pose(Pose(56, 88), 50, reverse=True)
        chassis.move_to_pose(Pose(44.3, 92, 0), 100)
        chassis.turn_to_heading(135, 100)
        chassis.move_to_pose(Pose(59.5, 78, 0), 100, reverse=True, timeout=1000)
        scraper.extend()
        intake.high_vel_high_goal()
        vex.wait(700, vex.MSEC)
        intake.score_long_goal()
        chassis.move_to_pose(Pose(24, 116), 100)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(9, 117), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_0, 180)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(48, 116), 100, reverse=True, timeout=1000)
        hood.open()
        vex.wait(1200, vex.MSEC)
        chassis.move_to_pose(Pose(45, 23.5), 100, timeout=1000)
        hood.close()
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
    
    def right_7_1(self):
        chassis.initialize(Pose(21.5, 54.75, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        color_sort_thread = vex.Thread(intake_sorter.sort)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(57.7, 42.5), 50)
        chassis.move_to_pose(Pose(64.1, 30.5), 60, timeout=1000)
        scraper.extend()
        vex.wait(500, vex.MSEC)
        chassis.move_to_pose(Pose(56, 51), 50, reverse=True)
        chassis.move_to_pose(Pose(49, 47.3), 100)
        chassis.turn_to_heading(45, 100)
        scraper.retract()
        vex.wait(300, vex.MSEC)
        chassis.move_to_pose(Pose(61, 61), 100, timeout=1000)
        intake.score_low_goal()
        vex.wait(1200, vex.MSEC)
        intake.score_long_goal()
        scraper.extend()
        chassis.move_to_pose(Pose(24, 23.5), 100, reverse=True)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(9, 23.5), 50, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.distance_reset(distance_sensor_0, 180)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(50, 23.5), 100, reverse=True, timeout=1000)
        hood.open()
        




        

    
    def skills(self):
        chassis.initialize(Pose(21.5, 86.5, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(56.7, 97, 0), 60)
        chassis.move_to_pose(Pose(44.3, 92, 0), 100, reverse=True)
        chassis.turn_to_heading(135, 100)
        chassis.move_to_pose(Pose(59.5, 78, 0), 100, reverse=True, timeout=1000)
        intake.high_vel_high_goal()
        vex.wait(1500, vex.MSEC)
        scraper.extend()
        chassis.move_to_pose(Pose(24, 116, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.low_vel_long_goal()
        chassis.move_to_pose(Pose(9, 117, 0), 60, timeout=3000)
        vex.wait(200, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.move_to_pose(Pose(19, 117, 0), 100, in_motion_chain=True, reverse=True)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(45, 128.5), 100, in_motion_chain=True, reverse=True)
        chassis.turn_to_heading(180, 100)
        intake.stop_intake()
        chassis.move_to_pose(Pose(104, 128.5), 100, in_motion_chain=True, reverse=True)
        scraper.retract()
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(121, 117), 100, reverse=True)
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.move_to_pose(Pose(94, 118), 70, reverse=True, timeout=1000)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.drive_for_time(50, 300)
        scraper.extend()
        hood.close()
        chassis.move_to_pose(Pose(140, 118), 50, timeout=3000)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.distance_reset(distance_sensor_0, 0)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(95, 118), 70, reverse=True, timeout=1000)
        intake.score_long_goal()
        hood.open()
        vex.wait(1500, vex.MSEC)
        scraper.retract()
        chassis.move_to_pose(Pose(124, 104), 100, timeout=1500)
        chassis.move_to_pose(Pose(135.3, 87), 100, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 0)
        hood.close()
        chassis.drive_for_time(55, 2350)
        chassis.distance_reset(distance_sensor_0, 270)
        chassis.distance_reset(distance_sensor_90, 0)
        chassis.move_to_pose(Pose(134, 55), 100, reverse=True, timeout=1500)
        chassis.distance_reset(distance_sensor_90, 0)
        chassis.move_to_pose(Pose(113, 24), 100, timeout=1500)
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(94, 24), 100, reverse=True, timeout=1000)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.drive_for_time(50, 300)
        hood.close()
        scraper.extend()
        chassis.move_to_pose(Pose(140, 24), 50, timeout=3000)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.distance_reset(distance_sensor_0, 0)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(122, 24), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(96, 9), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.turn_to_heading(0, 100)
        intake.stop_intake()
        chassis.move_to_pose(Pose(44, 9), 100, reverse=True, timeout=2000, in_motion_chain=True)
        scraper.retract()
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(28, 24), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.move_to_pose(Pose(48, 24), 100, reverse=True, timeout=1000)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.drive_for_time(50, 300)
        hood.close()
        scraper.extend()
        chassis.move_to_pose(Pose(9, 23), 50, timeout=3000)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(50, 23), 100, reverse=True, timeout=1000)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.low_vel_long_goal()
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 270)
        scraper.retract()
        chassis.move_to_pose(Pose(24, 24), 100, timeout=1000)
        print("Pose after thing: " + str(chassis.get_pose()))
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.turn_to_heading(45, 100)
        hood.close()
        chassis.move_to_pose(Pose(61, 61), 50, timeout=1500)
        chassis.drive_for_time(-50, 150)
        print("Pose after low goal: " + str(chassis.get_pose()))
        intake.score_low_goal()
        vex.wait(2000, vex.MSEC)
        chassis.move_to_pose(Pose(24, 24), 100, timeout=1000, reverse=True)
        chassis.move_to_pose(Pose(8, 48), 100, timeout=1000)
        chassis.turn_to_heading(95, 100)
        scraper.extend()
        intake.score_long_goal()
        park_zone_sense.park(60, 3000)
        scraper.retract()
    
    def skills_102(self):
        global ALLIANCE_COLOR
        chassis.initialize(Pose(7.75, 52.5, 90))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        #park zone cross
        intake.score_long_goal()
        chassis.drive_for_time(65, 300)
        chassis.drive_for_time(55, 1400)
        chassis.distance_reset(distance_sensor_0, 90)
        chassis.distance_reset(distance_sensor_90, 180)
        print("Pose after cross: " + str(chassis.get_pose()))
        chassis.move_to_arced_pose(Pose(5, 98), 100, in_motion_chain=True)
        chassis.distance_reset(distance_sensor_0, 90)
        chassis.distance_reset(distance_sensor_90, 180)
        print("Pose after 2nd reset: " + str(chassis.get_pose()))
        chassis.turn_to_heading(45, 100)
        chassis.move_to_pose(Pose(26, 115), 100, in_motion_chain=True)
        chassis.distance_reset(distance_sensor_90, 90)


        #getting 1 block from the mid pil
        chassis.turn_to_heading(0, 100, 250)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.turn_to_heading(315, 100)
        chassis.move_to_pose(Pose(49, 89), 60)
        chassis.turn_to_heading(135, 100)
        intake.stop_intake()

        #scoring high goal
        chassis.move_to_pose(Pose(60, 78.5), 60, reverse=True, timeout=1500)
        ALLIANCE_COLOR = vex.Color.BLUE
        intake_sorter.set_alliance_color(ALLIANCE_COLOR)
        chassis.turn_to_heading(145, 100, 250)
        chassis.drive_for_time(-80, 300)
        intake.score_high_goal_skills()
        intake_sorter.wait_until_opposite_color(3000)
        intake.score_low_goal()
        intake.spin_scoring_stage(-30)
        vex.wait(300, vex.MSEC)
        intake.stop_intake()


        #going to matchloader #1
        scraper.extend()
        chassis.move_to_pose(Pose(24, 116, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.low_vel_long_goal()
        hood.close()

        #matchloading #1
        chassis.move_to_pose(Pose(9, 117, 0), 60, timeout=2000)
        vex.wait(200, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_0, 180)

        #moving behind first long goal
        chassis.move_to_pose(Pose(40, 129.5), 100, reverse=True, timeout=1000, in_motion_chain=True)
        intake.stop_intake()
        print("Pose (???): " + str(chassis.get_pose()))
        tracking_thread = vex.Thread(lambda: chassis.track_along_wall(distance_sensor_0, 90))
        chassis.move_to_pose(Pose(104, 132), 100, reverse=True, timeout=2000, in_motion_chain=True)
        tracking_thread.stop()
        scraper.retract()
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(121, 117), 100, reverse=True, timeout=1000)

        #final move to score pos
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.move_to_pose(Pose(94, 118), 100, reverse=True, timeout=1000)

        #SCORE!!!
        hood.open()
        intake.score_long_goal()

        #moving to matchload #2
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.drive_for_time(50, 300)
        scraper.extend()
        hood.close()

        #matchloading #2
        chassis.move_to_pose(Pose(140, 118), 50, timeout=2000)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.distance_reset(distance_sensor_0, 0)
        vex.wait(200, vex.MSEC)

        #moving to score pos #2
        chassis.move_to_pose(Pose(94, 118), 100, reverse=True, timeout=1000)

        #SCORE!!!
        hood.open()
        intake.low_vel_long_goal()
        vex.wait(1500, vex.MSEC)
        scraper.retract()

        #park zone cross v2
        chassis.move_to_arced_pose(Pose(135.6, 87), 100, timeout=1500)
        print("Chassis pose @ blue cross: " + str(chassis.get_pose()))
        chassis.turn_to_heading(277, 100, timeout=300)
        chassis.distance_reset(distance_sensor_90, 0)
        hood.close()
        chassis.drive_for_time(65, 300)
        chassis.drive_for_time(55, 1700)
        chassis.distance_reset(distance_sensor_0, 270)
        chassis.distance_reset(distance_sensor_90, 0)

        #score the blue park blocks
        chassis.move_to_pose(Pose(113, 24), 100, timeout=1500)
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(94, 24), 100, reverse=True, timeout=1000)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 270)

        #pick 2nd high goal blocks up
        chassis.move_to_arced_pose(Pose(106.5, 33.2), 100, timeout=1000)
        hood.close()
        chassis.turn_to_heading(135, 100, 500)
        chassis.move_to_pose(Pose(99, 39.2), 50)
        
        chassis.turn_to_heading(315, 100, 900)
        #score 2nd high goal
        chassis.move_to_pose(Pose(81.2, 59.8), 60, reverse=True, timeout=1000)
        print("High goal b4 turn: " + str(chassis.get_pose()))
        chassis.turn_to_heading(315, 100, 250)
        intake.score_low_goal()
        chassis.drive_for_time(-30, 300)
        intake.stop_intake()
        print("High goal after turn: " + str(chassis.get_pose()))
        intake.score_high_goal_without_reverse()
        intake_sorter.wait_until_opposite_color(3000)
        intake.stop_intake()
        

        chassis.move_to_pose(Pose(113, 24), 100, timeout=1500)
        intake.score_long_goal()
        hood.close()
        scraper.extend()
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(140, 24), 50, timeout=2000)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.distance_reset(distance_sensor_0, 0)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(122, 24), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(96, 9), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.turn_to_heading(0, 100)
        intake.stop_intake()
        chassis.move_to_pose(Pose(44, 9), 100, reverse=True, timeout=2000, in_motion_chain=True)
        scraper.retract()
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(28, 24), 100, reverse=True, timeout=1000, in_motion_chain=True)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.move_to_pose(Pose(48, 24), 100, reverse=True, timeout=1000)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.drive_for_time(50, 300)
        hood.close()
        scraper.extend()
        chassis.move_to_pose(Pose(9, 23), 50, timeout=3000)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(50, 23), 100, reverse=True, timeout=1500)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.low_vel_long_goal()
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        scraper.retract()
        chassis.move_to_arced_pose(Pose(8, 48), 100, timeout=1000)
        chassis.turn_to_heading(95, 100, timeout=200)
        intake.score_long_goal()
        scraper.extend()
        park_zone_sense.park(60, 3000)





        



    

class AutoSelector:
    def __init__(self, auto_macro: AutoMacros):
        global SELECTED_AUTO_MACRO
        self.auto_macro = auto_macro
        SELECTED_AUTO_MACRO = "Left 8 Long Goal"
        self.autos = ["Left 8 Long Goal", "Right 8 Long Goal", "Left 6 + 1", "Right 6 + 1", "Solo AWP", "Skills"]
        self.auto_index = 0 # index of the current auto in the autos list
    
    def cycle_auto(self):
        global SELECTED_AUTO_MACRO
        self.auto_index = (self.auto_index + 1) % len(self.autos)
        SELECTED_AUTO_MACRO = self.autos[self.auto_index]
    
    def run_selected_auto(self):
        global SELECTED_AUTO_MACRO
        if SELECTED_AUTO_MACRO == self.autos[0]:
            self.auto_macro.left_8()
        elif SELECTED_AUTO_MACRO == self.autos[1]:
            self.auto_macro.right_8()
        elif SELECTED_AUTO_MACRO == self.autos[2]:
            self.auto_macro.left_7_1()
        elif SELECTED_AUTO_MACRO == self.autos[3]:
            self.auto_macro.right_7_1()
        elif SELECTED_AUTO_MACRO == self.autos[4]:
            self.auto_macro.sawp()
        elif SELECTED_AUTO_MACRO == self.autos[5]:
            self.auto_macro.skills()
    
    def select_auto(self, auto_macro):
        global SELECTED_AUTO_MACRO
        SELECTED_AUTO_MACRO = auto_macro
    
    def get_selected_auto(self):
        return SELECTED_AUTO_MACRO
    


autoMacro = AutoMacros()
autoSelector = AutoSelector(autoMacro)

gui.add_to_render(InfoBox("X", (0, 1), lambda: chassis.get_pose().x, gui), "posex")
gui.add_to_render(InfoBox("Y", (0, 2), lambda: chassis.get_pose().y, gui), "posey")
gui.add_to_render(InfoBox("Heading", (0, 3), lambda: chassis.get_pose().heading, gui), "poseheading")
gui.add_to_render(InfoBox("Selected Auto", (0, 4), lambda: autoSelector.get_selected_auto(), gui), "selected_auto")
gui.add_to_render(InfoBox("Alliance Color", (0, 5), lambda: get_alliance_color_string(), gui), "alliance_color")

render_thread = vex.Thread(gui.render_task)
# intake_sorter_thread = vex.Thread(intake_sorter.sort)


def start_auto_tracking():
    # AUTO START
    # chassis.initialize(Pose(21.5, 86.5, 0))
    # RIGHT 8 AUTO
    # chassis.initialize(Pose(21.5, 54.75, 0))

    #SKILLS 102
    # chassis.initialize(Pose(7.75, 52.5, 90))
    chassis.initialize(Pose(0, 0, 0))
    chassis.start_localization()

def test_dsr():
    chassis.distance_reset(distance_sensor_0, 90)

def autonomous():
    global run_opcontrol
    run_opcontrol = False
    timer = vex.Timer()
    start_time = timer.time(vex.SECONDS)



    #OVERRIDE CODE
    # auto_thread = vex.Thread(autoSelector.run_selected_auto)
    # while True:
    #     if controller.buttonDown.pressing():
    #         auto_thread.stop()
    #         break
    # op_control()
    # end_time = timer.time(vex.SECONDS)
    # print("Auto time: " + str(end_time - start_time) + " seconds")

    # TEST AUTOs
    chassis.initialize(Pose(0, 0, 180))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    intake.score_long_goal()
    chassis.drive_for_time(20, 400)
    vex.wait(500, vex.MSEC)
    chassis.arc_for_time(40, 50, 600)
    for _ in range(3):
        chassis.arc_for_time(-30, 70, 150)
        chassis.arc_for_time(70, -30, 150)
    vex.wait(500, vex.MSEC)
    chassis.turn_to_heading(180, 100, timeout=100)
    chassis.drive_for_time(-50, 700)
    chassis.distance_reset(distance_sensor_0, 180)
    chassis.distance_reset(distance_sensor_270, 90)
    vex.wait(500, vex.MSEC)
    chassis.turn_to_heading(90, 100, timeout=200)
    chassis.move_to_pose(Pose(24, 116), 80, timeout=1000)
    vex.wait(200, vex.MSEC)
    chassis.distance_reset(distance_sensor_0, 90)
    chassis.distance_reset(distance_sensor_90, 180)
    # chassis.turn_to_heading(315, 100, timeout=400)
    # chassis.move_to_pose(Pose(49, 95), 50, timeout=1000)
    # scraper.extend()
    # chassis.turn_to_heading(225, 100, timeout=200)
    # chassis.move_to_pose(Pose(58.5, 84), 50, timeout=1000, reverse=True)
    # intake.score_high_goal_skills()



    # chassis.distance_reset(distance_sensor_0, 90)
    # chassis.distance_reset(distance_sensor_90, 180)
    # print("Pose after cross: " + str(chassis.get_pose()))
    # chassis.move_to_arced_pose(Pose(5, 98), 100, in_motion_chain=True)
    run_opcontrol = True
    vex.wait(200, vex.MSEC)
    chassis.set_brake_mode(vex.BrakeType.COAST)

controller.buttonUp.pressed(toggle_alliance_color)
controller.buttonLeft.pressed(autonomous)
controller.buttonRight.pressed(start_auto_tracking)

#intake bindings
controller.buttonR1.pressed(intake.toggle_long_goal)
controller.buttonL1.pressed(intake.toggle_high_goal)
controller.buttonL2.pressed(intake.toggle_low_goal)
controller.buttonR2.pressed(descore.toggle)
controller.buttonX.pressed(hood.toggle)
controller.buttonA.pressed(scraper.toggle)
controller.buttonB.pressed(autoSelector.cycle_auto)

#PLEASE REMEMBER TO PUT THIS BACK FOR COMP
competition = vex.Competition(op_control, autonomous)

#debug
# controller.buttonB.pressed(autonomous)


# controller.buttonB.pressed(autonomous)


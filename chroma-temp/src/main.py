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
from odom import TrackingWheels, TrackingWheel, DriveTracker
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
from subsystems.intake import Intake
from subsystems.blocker import Hood
from subsystems.scraper import Scraper
from subsystems.descore import Descore

# configuration
brain=vex.Brain()
controller=vex.Controller()
gui = GUI(brain)
#Drivewrapper setup

left_motor_a = vex.Motor(vex.Ports.PORT12, vex.GearSetting.RATIO_6_1, True)
left_motor_b = vex.Motor(vex.Ports.PORT13, vex.GearSetting.RATIO_6_1, True)
left_motor_c = vex.Motor(vex.Ports.PORT14, vex.GearSetting.RATIO_6_1, False)

right_motor_a = vex.Motor(vex.Ports.PORT17, vex.GearSetting.RATIO_6_1, True)
right_motor_b = vex.Motor(vex.Ports.PORT18, vex.GearSetting.RATIO_6_1, False)
right_motor_c = vex.Motor(vex.Ports.PORT19, vex.GearSetting.RATIO_6_1, False) 

drivetrain = DriveWrapper(
                        left_motor_group=(left_motor_a, left_motor_b, left_motor_c),
                        right_motor_group=(right_motor_a, right_motor_b, right_motor_c),
                        wheel_diameter=2.75,
                        gear_ratio=36/48,
                        linear_axis_joystick=controller.axis3,
                        angular_axis_joystick=controller.axis1,
                        brake_mode=vex.BrakeType.HOLD)

#Localization setup configuration
imu = Imu(vex.Inertial(vex.Ports.PORT1))

# Distance sensors (hardware) and offsets aligned to simulator
distance_sensor_0 = DistanceSensor(vex.Distance(vex.Ports.PORT7), Pose(6.6, -2.7, 0))
distance_sensor_90 = DistanceSensor(vex.Distance(vex.Ports.PORT8), Pose(4.25, 5, 90))
distance_sensor_180 = DistanceSensor(vex.Distance(vex.Ports.PORT9), Pose(-3.75, -3.125, 180))
distance_sensor_270 = DistanceSensor(vex.Distance(vex.Ports.PORT10), Pose(4.25, -5, 270))


linear_tracker = TrackingWheel(
    encoder=vex.Rotation(vex.Ports.PORT6),
    wheel_diameter=2,
    offset=3/8)


# linear_tracking_wheel = TrackingWheel(
#     encoder=vex.Rotation(vex.Ports.PORT18),
#     wheel_diameter=2,
#     offset=0)
# horizontal_tracking_wheel = TrackingWheel(
#     encoder=vex.Rotation(vex.Ports.PORT17),
#     wheel_diameter=2,
#     offset=0)


odometry = TrackingWheels(
    linear_tracker=linear_tracker)

SELECTED_AUTO_MACRO = None

localization = Localization(odometry=odometry, imu=imu)

#motion control
linear_pid = PID(4.4, 0, 1, 10)
horizontal_pid = PID(6, 0, 1)
angular_pid = PID(2.3, 0, 130)

motion_control = MotionControl(
    localization=localization, 
    linear_pid=linear_pid,
    horizontal_pid=horizontal_pid,
    angular_pid=angular_pid)

#Chassis
chassis = Chassis(
    drive_wrapper=drivetrain,
    localization=localization,
    motion_control=motion_control)

#Intake
intake = Intake(
    first_stage=vex.Motor(vex.Ports.PORT2, vex.GearSetting.RATIO_6_1, True),
    second_stage=vex.Motor(vex.Ports.PORT3, vex.GearSetting.RATIO_6_1, True),
    scoring_stage=vex.Motor(vex.Ports.PORT4, vex.GearSetting.RATIO_6_1, False))

#Blocker
hood = Hood(
    hood=vex.DigitalOut(brain.three_wire_port.c))

#Scraper
scraper = Scraper(
    piston=vex.DigitalOut(brain.three_wire_port.a))

#Descore
descore = Descore(
    descore=vex.DigitalOut(brain.three_wire_port.b))


# chassis.initialize(Pose(24, 48, 0))

def localization_log():
    while True:
        print(chassis.localization.pose)
        vex.wait(100, vex.MSEC)

def op_control():
    chassis.set_brake_mode(vex.BrakeType.COAST)
    while True:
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
    def right_7_long_goal(self):
        chassis.initialize(Pose(21 + 3/8, 55, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 48, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(52, 48, 0), 60)
        chassis.turn_to_heading(225, 100)
        chassis.move_to_pose(Pose(30, 28, 0), 100)
        scraper.toggle()
        chassis.move_to_pose(Pose(15, 26, 180), 50, 3000)
        chassis.drive_for_time(10, 400)
        vex.wait(200, vex.MSEC)
        chassis.drive_for_time(10, 400)
        intake.stop_intake()
        hood.open()
        vex.wait(1000, vex.MSEC)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(60, 24, 0), 100, timeout=1400)
        intake.score_long_goal()
        vex.wait(4000, vex.MSEC)
        hood.close()
        chassis.turn_to_heading(180, 100)
        chassis.drive_for_time(40, 500)
        chassis.drive_for_time(-100, 700)

    
    def left_7_long_goal(self):
        #reflect over y=72
        chassis.initialize(Pose(21 + 3/8, 89, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 96, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(52, 96, 0), 60)
        chassis.turn_to_heading(135, 100)
        chassis.move_to_pose(Pose(30, 110, 0), 100, in_motion_chain=True)
        scraper.toggle()
        chassis.move_to_pose(Pose(15, 112, 180), 50, 3000)
        chassis.drive_for_time(10, 1500)
        intake.stop_intake()
        hood.open()
        vex.wait(1000, vex.MSEC)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(60, 117, 0), 100, timeout=1200)
        intake.score_long_goal()
        vex.wait(4000, vex.MSEC)
        hood.close()
        chassis.turn_to_heading(180, 100)
        chassis.drive_for_time(40, 500)
        chassis.drive_for_time(-100, 700)


    def skills(self):
        chassis.initialize(Pose(15.75, 55.5, 270))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        #perhaps this move is wrong? causes match loader alignment issues. film video to be sure
        chassis.move_to_pose(Pose(30, 24, 0), 100)
        # chassis.distance_reset(distance_sensor_0, 270)
        scraper.extend()
        intake.score_long_goal()
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        vex.wait(200, vex.MSEC)
        
        chassis.move_to_pose(Pose(9, 24, 180), 90, 3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.stop_intake()
        chassis.drive_for_time(-30, 200)
        chassis.turn_to_heading(225, 100)
        chassis.move_to_pose(Pose(30, 30, 0), 100, timeout=1200)
        chassis.turn_to_heading(45, 100)
        intake.score_long_goal()
        scraper.retract()
        chassis.move_to_pose(Pose(53, 53, 0), 40, timeout=3000)
        scraper.extend()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(30, 24, 0), 100)
        intake.stop_intake()
        # chassis.distance_reset(distance_sensor_90, 270)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(48, 24, 0), 100, timeout=1200)
        hood.open()
        intake.score_long_goal()
        chassis.distance_reset(distance_sensor_90, 270)
        vex.wait(2000, vex.MSEC)
        chassis.move_to_pose(Pose(35, 24, 0), 100, timeout=700)
        scraper.retract()
        hood.close()
        chassis.move_to_pose(Pose(48, 24, 0), 100, timeout=400)
        chassis.move_to_pose(Pose(24, 40), 100)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(96, 40), 100, in_motion_chain=True)
        scraper.extend()
        intake.score_long_goal()
        chassis.move_to_pose(Pose(121, 24), 60)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(140, 24), 60, timeout=3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 0)
        chassis.distance_reset(distance_sensor_270, 270)
        chassis.move_to_pose(Pose(96, 24), 100, timeout=1500)
        chassis.distance_reset(distance_sensor_270, 270)
        hood.open()
        intake.score_long_goal()
        vex.wait(2000, vex.MSEC)
        
        '''
        SECTION 1 finished

        delete the bottom code when done (instantiation stuff to segment skills)
        '''
        # chassis.initialize(Pose(98.75, 23.75, 0))
        # chassis.start_localization()
        # chassis.set_brake_mode(vex.BrakeType.HOLD)
        # chassis.distance_reset(distance_sensor_270, 270)
        # blocker.open()
        # intake.score_long_goal()

        # '''stuff to delete section finished'''

        chassis.move_to_pose(Pose(105, 28), 80, timeout=1000)
        chassis.turn_to_heading(90, 100)
        chassis.move_to_pose(Pose(108, 116), 100, timeout=3000)
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_90, 90)
        scraper.extend()
        hood.close()
        chassis.move_to_pose(Pose(140, 120), 90, timeout=3000)
        vex.wait(100, vex.MSEC)
        intake.stop_intake()
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 0)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.drive_for_time(-30, 200)
        chassis.turn_to_heading(45, 100)
        chassis.move_to_pose(Pose(114, 114), 100, timeout=1200)
        chassis.turn_to_heading(225, 100)
        scraper.retract()
        intake.score_long_goal()
        chassis.move_to_pose(Pose(90, 90), 40, timeout=3000)
        scraper.extend()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(114, 120), 100, timeout=3000)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(96, 120), 100, timeout=1500)
        hood.open()
        vex.wait(2000, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 90)
        scraper.retract()
        chassis.move_to_pose(Pose(104, 120), 100, timeout=700)
        hood.close()
        chassis.move_to_pose(Pose(96, 120), 100, timeout=400)
        chassis.move_to_pose(Pose(114, 120), 100)
        chassis.turn_to_heading(225, 100)
        chassis.move_to_pose(Pose(96, 100), 100)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(48, 102), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(24, 120), 100, timeout=1000)
        chassis.turn_to_heading(180, 100)
        scraper.extend()
        vex.wait(500, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(9, 120), 100, timeout=3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(48, 120), 100, timeout=1600)
        hood.open()
        vex.wait(2000, vex.MSEC)
        scraper.retract()


        '''
        SECTION 2 finished

        delete the bottom code when done (instantiation stuff to segment skills)
        '''
        # chassis.initialize(Pose(43, 117.5, 180))
        # chassis.start_localization()
        # chassis.set_brake_mode(vex.BrakeType.HOLD)

        '''stuff to delete section finished'''


        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(14.5, 105), 100, timeout=2000)
        hood.close()
        chassis.turn_to_heading(77, 100)
        # chassis.drive_for_time(-70, 1500)
        chassis.move_to_pose(Pose(8, 72), 80, timeout= 1700)


        



    

class AutoSelector:
    def __init__(self, auto_macro: AutoMacros):
        global SELECTED_AUTO_MACRO
        self.auto_macro = auto_macro
        SELECTED_AUTO_MACRO = "Skills"
    
    def run_selected_auto(self):
        global SELECTED_AUTO_MACRO
        if SELECTED_AUTO_MACRO == "Left 7 Long Goal":
            self.auto_macro.left_7_long_goal()
        elif SELECTED_AUTO_MACRO == "Right 7 Long Goal":
            self.auto_macro.right_7_long_goal()
        elif SELECTED_AUTO_MACRO == "Skills":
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

render_thread = vex.Thread(gui.render_task)
intake_antijam = vex.Thread(lambda: intake.unjam_mid_stage(hood))

def autonomous():
    timer = vex.Timer()
    start_time = timer.time(vex.SECONDS)
    autoSelector.run_selected_auto()
    end_time = timer.time(vex.SECONDS)
    print("Total time: " + str(end_time - start_time))
    # TEST AUTOs
    # chassis.initialize(Pose(0, 0, 180))
    # chassis.start_localization()
    # chassis.set_brake_mode(vex.BrakeType.HOLD)
    # # chassis.move_to_pose(Pose(24, 0, 0), 100, in_motion_chain=True)
    # # chassis.move_to_pose(Pose(30, 48, 0), 40)
    # chassis.move_to_pose(Pose(48, 0, 0), 100)
    # # chassis.turn_to_heading(45, 100)

controller.buttonY.pressed(autonomous)

#intake bindings
controller.buttonR1.pressed(intake.toggle_long_goal)
controller.buttonL1.pressed(intake.toggle_high_goal)
controller.buttonL2.pressed(intake.toggle_low_goal)
controller.buttonR2.pressed(descore.toggle)
controller.buttonX.pressed(hood.toggle)
controller.buttonA.pressed(scraper.toggle)
controller.buttonB.pressed( lambda: autoSelector.select_auto("Left 7 Long Goal"))
# controller.buttonY.pressed( lambda: autoSelector.select_auto("Right 7 Long Goal"))

#PLEASE REMEMBER TO PUT THIS BACK FOR COMP
# competition = vex.Competition(op_control, autonomous)

#debug
# controller.buttonB.pressed(autonomous)


# controller.buttonB.pressed(autonomous)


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
run_opcontrol = True

#motion control
linear_pid = PID(4.4, 0, 0.1, 10)
angular_pid = PID(2.3, 0.001, 16)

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
    def right_7_long_goal(self):
        chassis.initialize(Pose(21 + 3/8, 55, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 51, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 44, 0), 70)
        chassis.turn_to_heading(210, 100)
        chassis.move_to_pose(Pose(32, 24, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        scraper.toggle()
        chassis.move_to_pose(Pose(9, 24, 180), 50, 1200)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.stop_intake()
        hood.open()
        chassis.move_to_pose(Pose(48, 24, 0), 100, timeout=1000)
        intake.score_long_goal()
        vex.wait(2500, vex.MSEC)

    
    def left_7_long_goal(self):
        #reflect over y=72
        chassis.initialize(Pose(21 + 3/8, 89, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 93, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 99, 0), 70)
        chassis.turn_to_heading(150, 100)
        chassis.move_to_pose(Pose(32, 120, 0), 100)
        chassis.turn_to_heading(180, 100)
        scraper.toggle()
        chassis.move_to_pose(Pose(9, 119, 180), 50, 1600)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.stop_intake()
        hood.open()
        chassis.move_to_pose(Pose(48, 119, 0), 100, timeout=1000)
        intake.score_long_goal()
        vex.wait(2500, vex.MSEC)
    
    def right_6_1(self):
        chassis.initialize(Pose(21 + 3/8, 55, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 51, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 44, 0), 70)
        chassis.turn_to_heading(45, 100)
        chassis.move_to_pose(Pose(57.5, 59, 0), 60)
        intake.score_low_goal()
        vex.wait(1300, vex.MSEC)
        intake.stop_intake()
        chassis.move_to_pose(Pose(50, 50, 0), 60)
        chassis.turn_to_heading(210, 100)
        chassis.move_to_pose(Pose(32, 24, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.score_long_goal()
        scraper.toggle()
        chassis.move_to_pose(Pose(9, 24, 180), 50, 1200)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        intake.stop_intake()
        hood.open()
        chassis.move_to_pose(Pose(48, 22, 0), 100, timeout=1000)
        scraper.retract()
        intake.score_long_goal()
        vex.wait(2500, vex.MSEC)
    
    def left_6_1(self):
        chassis.initialize(Pose(21 + 3/8, 89, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(39, 93, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 99, 0), 70)
        chassis.turn_to_heading(135, 100)
        chassis.move_to_pose(Pose(59, 82, 0), 60, timeout=1000)
        intake.score_low_goal()
        vex.wait(400, vex.MSEC)
        intake.score_high_goal()
        vex.wait(1200, vex.MSEC)
        intake.stop_intake()

        chassis.move_to_pose(Pose(32, 120, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_270, 90)
        scraper.toggle()
        intake.score_long_goal()
        chassis.move_to_pose(Pose(9, 119, 180), 50, 1600)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.stop_intake()
        hood.open()
        chassis.move_to_pose(Pose(48, 119, 0), 100, timeout=1000)
        scraper.retract()
        intake.score_long_goal()
        vex.wait(2500, vex.MSEC)
    
    def new_skills(self):
        chassis.initialize(Pose(21.5, 86.5, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(50.3, 94, 0), 60)
        chassis.move_to_pose(Pose(44.3, 92, 0), 100, reverse=True)
        chassis.move_to_pose(Pose(60, 77.1, 0), 100, reverse=True, timeout=1000)
        intake.score_high_goal()
        vex.wait(1500, vex.MSEC)
        scraper.extend()
        chassis.move_to_pose(Pose(24, 116, 0), 100)
        chassis.turn_to_heading(180, 100)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.score_long_goal()
        chassis.move_to_pose(Pose(9, 117, 0), 90, timeout=3000)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.move_to_pose(Pose(19, 117, 0), 100, in_motion_chain=True, reverse=True)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(46, 128), 100, in_motion_chain=True, reverse=True)
        intake.stop_intake()
        chassis.move_to_pose(Pose(104, 128), 100, in_motion_chain=True, reverse=True)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(121, 117), 100, reverse=True)
        chassis.turn_to_heading(0, 100)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.move_to_pose(Pose(94, 117), 100, reverse=True, timeout=1500)
        hood.open()
        intake.score_long_goal()
        vex.wait(1500, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.drive_for_time(50, 100)
        hood.close()
        chassis.move_to_pose(Pose(140, 117), 80, timeout=3000)
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.distance_reset(distance_sensor_0, 0)
        vex.wait(200, vex.MSEC)
        chassis.move_to_pose(Pose(94, 117), 100, reverse=True, timeout=1500)
        vex.wait(1500, vex.MSEC)





    def skills(self):
        global run_opcontrol
        run_opcontrol = False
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
        
        chassis.move_to_pose(Pose(9, 23, 180), 90, 3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        print('Chassis pose after first match load: ' + str(chassis.get_pose()))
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
        chassis.move_to_pose(Pose(48, 24, 0), 100, timeout=1000)
        hood.open()
        intake.score_long_goal()
        chassis.distance_reset(distance_sensor_90, 270)
        print("chassis pose after first score: " + str(chassis.get_pose()))
        vex.wait(2500, vex.MSEC)
        chassis.move_to_pose(Pose(35, 24, 0), 100, timeout=700)
        scraper.retract()
        hood.close()
        chassis.move_to_pose(Pose(49, 24, 0), 100, timeout=600)
        hood.open()
        chassis.move_to_pose(Pose(24, 40), 100)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(96, 40), 100, in_motion_chain=True)
        scraper.extend()
        intake.score_long_goal()
        hood.close()
        chassis.move_to_pose(Pose(121, 26), 60)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(140, 26), 60, timeout=3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 0)
        chassis.distance_reset(distance_sensor_270, 270)
        print("chassis pose after second match load: " + str(chassis.get_pose()))
        chassis.move_to_pose(Pose(96, 24), 100, timeout=1200)
        chassis.distance_reset(distance_sensor_270, 270)
        hood.open()
        intake.low_vel_long_goal()
        print("chassis pose after second score: " + str(chassis.get_pose()))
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
        print("chassis pose after across field drive: " + str(chassis.get_pose()))
        scraper.extend()
        hood.close()
        chassis.move_to_pose(Pose(140, 121), 90, timeout=3000)
        vex.wait(100, vex.MSEC)
        intake.stop_intake()
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 0)
        chassis.distance_reset(distance_sensor_90, 90)
        print("chassis pose after third match load: " + str(chassis.get_pose()))
        chassis.drive_for_time(-30, 200)
        chassis.turn_to_heading(45, 100)
        chassis.move_to_pose(Pose(114, 114), 100, timeout=1200)
        chassis.turn_to_heading(225, 100)
        scraper.retract()
        intake.score_long_goal()
        chassis.move_to_pose(Pose(90, 90), 40, timeout=3000)
        scraper.extend()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(114, 118), 100, timeout=3000)
        chassis.turn_to_heading(0, 100)
        chassis.move_to_pose(Pose(96, 118.5), 100, timeout=1200)
        hood.open()
        print("chassis pose after third score: " + str(chassis.get_pose()))
        vex.wait(2000, vex.MSEC)
        chassis.distance_reset(distance_sensor_90, 90)
        scraper.retract()
        chassis.move_to_pose(Pose(104, 118), 100, timeout=700)
        hood.close()
        chassis.move_to_pose(Pose(96, 118), 100, timeout=400)
        chassis.move_to_pose(Pose(114, 118), 100)
        hood.open()
        chassis.turn_to_heading(225, 100)
        chassis.move_to_pose(Pose(96, 100), 100)
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(48, 102), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(24, 118), 100, timeout=1000)
        hood.close()
        chassis.turn_to_heading(180, 100)
        scraper.extend()
        vex.wait(500, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(9, 119), 100, timeout=3000)
        vex.wait(100, vex.MSEC)
        chassis.drive_for_time(40, 400)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.drive_for_time(-30, 200)
        print("chassis pose after fourth match load: " + str(chassis.get_pose()))
        chassis.move_to_pose(Pose(48, 122), 100, timeout=1300)
        hood.open()
        vex.wait(2000, vex.MSEC)
        print("chassis pose after fourth score: " + str(chassis.get_pose()))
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
        chassis.move_to_pose(Pose(8, 70), 80, timeout= 2500)


        



    

class AutoSelector:
    def __init__(self, auto_macro: AutoMacros):
        global SELECTED_AUTO_MACRO
        self.auto_macro = auto_macro
        SELECTED_AUTO_MACRO = "Right 7 Long Goal"
        self.autos = ["Left 7 Long Goal", "Right 7 Long Goal", "Right 6 + 1", "Left 6 + 1", "Skills"]
        self.auto_index = 1 # index of the current auto in the autos list
    
    def cycle_auto(self):
        global SELECTED_AUTO_MACRO
        self.auto_index = (self.auto_index + 1) % len(self.autos)
        SELECTED_AUTO_MACRO = self.autos[self.auto_index]
    
    def run_selected_auto(self):
        global SELECTED_AUTO_MACRO
        if SELECTED_AUTO_MACRO == self.autos[0]:
            self.auto_macro.left_7_long_goal()
        elif SELECTED_AUTO_MACRO == self.autos[1]:
            self.auto_macro.right_7_long_goal()
        elif SELECTED_AUTO_MACRO == self.autos[2]:
            self.auto_macro.right_6_1()
        elif SELECTED_AUTO_MACRO == self.autos[3]:
            self.auto_macro.left_6_1()
        elif SELECTED_AUTO_MACRO == self.autos[4]:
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

def start_auto_tracking():
    chassis.initialize(Pose(21.5, 86.5, 0))
    chassis.start_localization()

def autonomous():
    global run_opcontrol
    run_opcontrol = False
    autoSelector.auto_macro.new_skills()
    # TEST AUTOs
    
    # chassis.initialize(Pose(0, 0, 180))
    # chassis.start_localization()
    # chassis.set_brake_mode(vex.BrakeType.HOLD)
    # # chassis.move_to_pose(Pose(24, 0, 0), 100, in_motion_chain=True)
    # # chassis.move_to_pose(Pose(30, 48, 0), 40)
    # chassis.move_to_pose(Pose(48, 0, 0), 100, reverse=False)
    # # chassis.turn_to_heading(90, 100)
    run_opcontrol = True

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


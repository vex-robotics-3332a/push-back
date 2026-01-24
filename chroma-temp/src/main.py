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
from path_planning import Path, CubicBezierCurve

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


intake_sorter_thread = None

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
linear_tracker=TrackingWheel(
        encoder=vex.Rotation(vex.Ports.PORT16, True),
        wheel_diameter=2,
        offset=-3/8,
        gear_ratio=1)

odometry = Odometry(
    linear_tracker=linear_tracker)


localization = Localization(odometry=odometry, imu=imu)
run_opcontrol = True

#motion control
linear_pid = PID(3.7, 0, 0, 10)
angular_pid = PID(1.2, 0, 5)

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
    sorter=vex.Optical(vex.Ports.PORT15),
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
    global run_opcontrol, intake_sorter_thread
    if intake_sorter_thread is not None:
        intake_sorter_thread.stop()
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
    def rush_7_catch(self):
        vex.wait(800, vex.MSEC)
        scraper.extend()

    def left_7(self):
        global intake_sorter_thread
        chassis.initialize(Pose(24+1/4, 85+3/8, 0))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter_thread = vex.Thread(intake_sorter.sort)
        

        chassis.distance_reset(distance_sensor_90, 90)
        intake.score_long_goal()
        extend_thread = vex.Thread(self.rush_7_catch)
        chassis.move_to_pose(Pose(60.9689255,99.4), 50, timeout=2000)
        chassis.move_to_pose(Pose(26, 112), 100, timeout=2000, reverse=True)
        scraper.extend()
        intake.stop_intake()
        chassis.turn_to_heading(180, 100, timeout=700)
        chassis.distance_reset(distance_sensor_270, 90)
        intake.score_long_goal()
        chassis.move_to_pose(Pose(9, 117), 50, timeout=1500)
        hood.close()
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(44, 117), 100, timeout=1000, reverse=True)
        hood.open()
        vex.wait(1400, vex.MSEC)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.distance_reset(distance_sensor_270, 90)
        scraper.retract()
        chassis.move_to_pose(Pose(24, 107.5), 100, timeout=1000)
        chassis.turn_to_heading(180, 100, timeout=300)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(58, 106.5), 45, timeout=1500, reverse=True)

    def right_7(self):
        global intake_sorter_thread
        chassis.initialize(Pose(116.75, 85.375, 180))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter_thread = vex.Thread(intake_sorter.sort)
        
        chassis.distance_reset(distance_sensor_270, 90)
        intake.score_long_goal()
        extend_thread = vex.Thread(self.rush_7_catch)
        chassis.move_to_pose(Pose(80.03, 99.4), 50, timeout=2000)
        
        chassis.move_to_pose(Pose(115, 112), 100, timeout=2000, reverse=True)

        scraper.extend()
        intake.stop_intake()
        
        chassis.turn_to_heading(0, 100, timeout=700)
        
        chassis.distance_reset(distance_sensor_90, 90)
        
        intake.score_long_goal()
        
        chassis.move_to_pose(Pose(134, 117), 50, timeout=1500)
        
        hood.close()
        
        chassis.distance_reset(distance_sensor_0, 0)
        
        chassis.distance_reset(distance_sensor_90, 90)
        
        chassis.move_to_pose(Pose(97, 117), 100, timeout=1000, reverse=True)
        
        hood.open()
        vex.wait(1400, vex.MSEC)
        
        chassis.distance_reset(distance_sensor_90, 90)
        chassis.distance_reset(distance_sensor_90, 90)
        
        scraper.retract()
        
        chassis.move_to_pose(Pose(117, 126.5), 100, timeout=1000)
        
        chassis.turn_to_heading(0, 100, timeout=300)
        
        chassis.distance_reset(distance_sensor_0, 0)
        
        chassis.distance_reset(distance_sensor_90, 90)
        
        chassis.move_to_pose(Pose(83, 127.5), 45, timeout=1500, reverse=True)
    
    def sawp(self):
        chassis.initialize(Pose(23.75, 71.5, 90))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter_thread = vex.Thread(intake_sorter.sort)
        
        chassis.distance_reset(distance_sensor_90, 180)
        intake.score_long_goal()
        chassis.move_to_pose(Pose(23.75, 81), 100, timeout=400)
        chassis.distance_reset(distance_sensor_90, 180)
        chassis.move_to_pose(Pose(23.5, 28), 100, timeout=1500, reverse=True)
        scraper.extend()
        chassis.turn_to_heading(180, 100, timeout=200)
        
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.move_to_pose(Pose(6, 23.5), 50, timeout=1500)
        chassis.move_to_pose(Pose(43, 4), 100, timeout=1300, reverse=True)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        hood.open()
        vex.wait(700, vex.MSEC)
        hood.close()
        scraper.retract()
        chassis.move_to_pose(Pose(23.5, 24), 100)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_90, 270)
        chassis.turn_to_heading(45, 100, timeout=400)
        chassis.move_to_pose(Pose(49, 48), 70)
        chassis.move_to_pose(Pose(47, 105), 70)
        scraper.extend()
        chassis.turn_to_heading(135, 100, timeout=300)
        chassis.move_to_pose(Pose(60, 83), 100, timeout=1500, reverse=True)
        chassis.turn_to_heading(135, 50, timeout=200)
        chassis.drive_for_time(-35, 400)
        intake.high_vel_high_goal()
        hood.open()
        vex.wait(700, vex.MSEC)
        intake.score_low_goal()
        intake.spin_scoring_stage(100)
        hood.close()
        vex.wait(200, vex.MSEC)
        intake.stop_intake()
        chassis.move_to_pose(Pose(28, 111), 100, timeout=2000)
        intake.score_long_goal()
        chassis.move_to_pose(Pose(6, 117), 50, timeout=1500)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(43, 117), 100, reverse=True)
        hood.open()
        
        
        


        
    
    def new_skills(self):
        chassis.initialize(Pose(0, 0, 180))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)
        intake_sorter.set_alliance_color(vex.Color.BLUE)

        intake.score_long_goal()
        chassis.drive_for_time(20, 400)
        vex.wait(500, vex.MSEC)
        chassis.arc_for_time(40, 50, 600)
        for _ in range(3):
            chassis.arc_for_time(-30, 70, 150)
            chassis.arc_for_time(70, -30, 150)
        vex.wait(500, vex.MSEC)
        chassis.turn_to_heading(180, 100, timeout=100)
        chassis.drive_for_time(-50, 750)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        vex.wait(500, vex.MSEC)
        chassis.turn_to_heading(90, 100, timeout=200)
        chassis.move_to_pose(Pose(24, 116), 60, timeout=2000)
        vex.wait(200, vex.MSEC)
        chassis.distance_reset(distance_sensor_0, 90)
        chassis.distance_reset(distance_sensor_90, 180)
        chassis.turn_to_heading(315, 100, timeout=400)
        chassis.move_to_pose(Pose(49, 95), 50, timeout=1000)
        scraper.extend()
        chassis.turn_to_heading(135, 50, timeout=500)
        chassis.move_to_pose(Pose(59.3, 84.2), 50, timeout=1500, reverse=True)
        chassis.turn_to_heading(135, 50, timeout=200)
        chassis.drive_for_time(-35, 400)
        intake.score_high_goal_skills()
        intake_sorter.wait_until_opposite_color(3500)
        intake.spin_second_stage(-100)
        intake.spin_scoring_stage(-30)
        vex.wait(200, vex.MSEC)
        intake.stop_intake()
        chassis.move_to_pose(Pose(26, 117), 100, timeout=2000)
        intake.score_long_goal()
        chassis.turn_to_heading(180, 100, timeout=100)
        chassis.move_to_pose(Pose(9, 117), 50, timeout=1000)
        chassis.drive_for_time(50, 3000)
        chassis.distance_reset(distance_sensor_0, 180)
        chassis.distance_reset(distance_sensor_270, 90)
        chassis.move_to_pose(Pose(36, 136), 100, in_motion_chain=True, reverse=True)
        chassis.distance_reset(distance_sensor_270, 90)




        



    

class AutoSelector:
    def __init__(self, auto_macro: AutoMacros):
        global SELECTED_AUTO_MACRO
        self.auto_macro = auto_macro
        SELECTED_AUTO_MACRO = "Left 7 Rush"
        self.autos = ["Left 7 Rush", "Right 7 Rush", "Sawp"]
        self.auto_index = 0 # index of the current auto in the autos list
    
    def cycle_auto(self):
        global SELECTED_AUTO_MACRO
        self.auto_index = (self.auto_index + 1) % len(self.autos)
        SELECTED_AUTO_MACRO = self.autos[self.auto_index]
    
    def run_selected_auto(self):

        global SELECTED_AUTO_MACRO
        if SELECTED_AUTO_MACRO == self.autos[0]:
            self.auto_macro.left_7()
        elif SELECTED_AUTO_MACRO == self.autos[1]:
            self.auto_macro.right_7()
        elif SELECTED_AUTO_MACRO == self.autos[2]:
            self.auto_macro.sawp()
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
    chassis.initialize(Pose(0, 0, 0))
    chassis.start_localization()
    chassis.set_brake_mode(vex.BrakeType.HOLD)

    # autoSelector.run_selected_auto()
    the_bezier = CubicBezierCurve(Pose(0, 0, 0), Pose(30, 0, 0), Pose(0, 30, 0), Pose(40, 24, 0))
    the_path = Path(the_bezier)
    chassis.follow(the_path, 40, 10)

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

    # chassis.initialize(Pose(0, 0, 0))
    # chassis.start_localization()
    # chassis.set_brake_mode(vex.BrakeType.HOLD)

    # chassis.turn_to_heading(90, 100, timeout=float('inf'))

    run_opcontrol = True
    vex.wait(1000, vex.MSEC)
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


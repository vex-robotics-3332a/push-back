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
from motion_control import MotionControl, PID, MotionEvent
from hal.drivetrain import DriveWrapper
from chassis import Chassis
import math
from helpers import angle_difference
from gui import GUI, InfoBox, Button
from path_planning import Path, CubicBezierCurve
from physics_project import find_static_mu, find_kinetic_mu
#subsystems
from subsystems.parkZoneSense import ParkZoneSense
from subsystems.intake import Intake, IntakeSorter, IntakeLift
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

has_run_auto = False

drivetrain = DriveWrapper(
                        left_motor_group=(left_motor_a, left_motor_b, left_motor_c),
                        right_motor_group=(right_motor_a, right_motor_b, right_motor_c),
                        left_ignore = (0, 1),
                        right_ignore = (),
                        wheel_diameter=3.25,
                        gear_ratio=36/48,
                        linear_axis_joystick=controller.axis3,
                        angular_axis_joystick=controller.axis1,
                        brake_mode=vex.BrakeType.HOLD)

#Localization setup configuration
imu = Imu(vex.Inertial(vex.Ports.PORT20))

# Distance sensors (hardware) and offsets aligned to simulator
distance_sensor_0 = DistanceSensor(vex.Distance(vex.Ports.PORT7), Pose(3.76, -4, 0))
distance_sensor_90 = DistanceSensor(vex.Distance(vex.Ports.PORT8), Pose(-4.875, 4.25, 90))
# distance_sensor_180 = DistanceSensor(vex.Distance(vex.Ports.PORT9), Pose(-3.75, -3.125, 180))
distance_sensor_270 = DistanceSensor(vex.Distance(vex.Ports.PORT10), Pose(-4.875, -4.25, 270))

#Odometry

#bruh fuck odom
# linear_tracker=TrackingWheel(
#         encoder=vex.Rotation(vex.Ports.PORT16, True),
#         wheel_diameter=2,
#         offset=-3/8,
#         gear_ratio=1)

drive_tracker = TrackingWheel(
    encoder=drivetrain,
    wheel_diameter=3.25,
    offset=0,
    gear_ratio=36/48)

odometry = Odometry(
    linear_tracker=drive_tracker)


localization = Localization(
    odometry=odometry, 
    imu=imu)

run_opcontrol = True

#motion control
linear_pid = PID(3.05, 0, 0.9, 10)
angular_pid = PID(1.2, 0, 5)
pure_pursuit_pid = PID(0.5, 0, 5)
# angular_pid = PID(1, 0, 0)

motion_control = MotionControl(
    #motion control supports a  seperate lateral pid depending on the controller but angular delta does not need a seperate one
    localization=localization, 
    linear_pid=linear_pid,
    angular_pid=angular_pid,
    pure_pursuit_pid=pure_pursuit_pid)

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
    long_goal_sorter=vex.Optical(vex.Ports.PORT15),
    high_goal_sorter=vex.Optical(vex.Ports.PORT6),
    alliance_color=vex.Color.RED)

#Blocker
hood = Hood(
    hood=vex.DigitalOut(brain.three_wire_port.c))

#intake lift
intake_lift = IntakeLift(
    lift=vex.DigitalOut(brain.three_wire_port.d))

#Scraper
scraper = Scraper(
    piston=vex.DigitalOut(brain.three_wire_port.a))

#Descore
descore = Descore(
    descore=vex.DigitalOut(brain.three_wire_port.b))

#park cross thing
park_zone_sense = ParkZoneSense(
    park_zone_sensor=vex.Optical(vex.Ports.PORT11),
    chassis=chassis)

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

    if autoSelector.get_selected_auto() == "skills":
        #Automacro for skills thing
        autonomous()
        return
    else:
        while True:
            if run_opcontrol:
                chassis.op_control()
            vex.wait(20, vex.MSEC)

# localization_logger = vex.Thread(localization_log)
# mcl_logger = vex.Thread(log_mcl_info)
# err_logging = vex.Thread(log_distance_to_pt)


# chassis.initialize(Pose(15.5, 55.5, 270))
# chassis.start_localization()
# chassis.set_brake_mode(vex.BrakeType.HOLD)    
class AutoSelector:
    def __init__(self, autos: dict[str, callable]):
        global SELECTED_AUTO_MACRO
        self.auto_index = 0 # index of the current auto in the autos list
        SELECTED_AUTO_MACRO = list(autos.keys())[self.auto_index]
        self.autos = autos
    
    def cycle_auto(self):
        global SELECTED_AUTO_MACRO
        self.auto_index = (self.auto_index + 1) % len(self.autos)
        SELECTED_AUTO_MACRO = list(self.autos.keys())[self.auto_index]
    
    def run_selected_auto(self):
        if SELECTED_AUTO_MACRO in self.autos:
            self.autos[SELECTED_AUTO_MACRO]()
        else:
            print("Auto " + SELECTED_AUTO_MACRO + " not found")
    
    def get_selected_auto(self):
        return SELECTED_AUTO_MACRO
    

from autos.rush_7block_left import rush_7block_left
from autos.rush_7block_right import rush_7block_right
from autos.rush_6_block_left import rush_6_block_left
from autos.rush_6_block_right import rush_6_block_right
from autos.rush_high_goal import rush_high_goal
from autos.rush_low_goal import rush_low_goal
from autos.rush_low_goal_elim import rush_low_goal_elim
from autos.sawp import sawp
from autos.skills import skills
from autos.interview_demo import interview_demo
autos = {
    "rush_low_goal_elim": rush_low_goal_elim,
    "rush_6_block_left": rush_6_block_left,
    "rush_6_block_right": rush_6_block_right,
    "rush_7block_left": rush_7block_left,
    "rush_7block_right": rush_7block_right,
    "rush_high_goal": rush_high_goal,
    "rush_low_goal": rush_low_goal,
    "sawp": sawp,
    "skills": skills
}
autoSelector = AutoSelector(autos=autos)

gui.add_to_render(InfoBox("X", (0, 1), lambda: chassis.get_pose().x, gui), "posex")
gui.add_to_render(InfoBox("Y", (0, 2), lambda: chassis.get_pose().y, gui), "posey")
gui.add_to_render(InfoBox("Heading", (0, 3), lambda: chassis.get_pose().heading, gui), "poseheading")
gui.add_to_render(InfoBox("Selected Auto", (0, 4), lambda: autoSelector.get_selected_auto(), gui), "selected_auto")
gui.add_to_render(InfoBox("Alliance Color", (0, 5), lambda: get_alliance_color_string(), gui), "alliance_color")

render_thread = vex.Thread(gui.render_task)
intake_blocker_thread = vex.Thread(hood.regulate_intake_speed)


def start_auto_tracking():
    # AUTO START
    # chassis.initialize(Pose(21.5, 86.5, 0))
    # RIGHT 8 AUTO
    # chassis.initialize(Pose(21.5, 54.75, 0))

    #SKILLS 102
    # chassis.initialize(Pose(7.75, 52.5, 90))
    chassis.initialize(Pose(0, 0, 0))
    chassis.start_localization()



def autonomous():
    global run_opcontrol, has_run_auto
    if has_run_auto:
        return
    # has_run_auto = True
    run_opcontrol = False
    timer = vex.Timer()
    start_time = timer.time(vex.SECONDS)
    # chassis.initialize(Pose(0, 0, 0))
    # chassis.start_localization()
    
    # chassis.move_to_pose(Pose(48, 0, 0), 40)
    # print("encoder val: " + str(linear_tracker.encoder.position()))
    # chassis.set_brake_mode(vex.BrakeType.HOLD)
    #high goal segment
    



    # rush_7block_left()
    # path = Path([CubicBezierCurve(Pose(0, 0, 0), Pose(24, 0, 0), Pose(20, 15, 0), Pose(40, 15, 0), 100, 0.1)])
    # chassis.follow(path, 10, look_ahead_scale = 0.09, min_speed = 50, in_motion_chain = True)
    # chassis.move_to_pose(Pose(80, 15, 0), 100, min_speed = 20)
    # chassis.move_to_pose(Pose(24, 0, 0), 100)
    # chassis.move_to_pose(Pose(24, 0, 0), 100, min_speed = 100, in_motion_chain = True)
    # chassis.stop()
    # intake.score_low_goal()
    # path = Path([CubicBezierCurve(chassis.get_pose(), Pose(24, 0, 0), Pose(20, 15, 0), Pose(40, 15, 0), 100, 0.1)])
    # chassis.follow(path, 10, look_ahead_scale = 0.09, min_speed = 25)
   
    # vex.wait(500)
    # intake.stop_intake()
    # chassis.drive_for_time(50, 300)
    # intake.eject_sequence()
    # localization.start_log_task()
    # skills()
    autoSelector.run_selected_auto()
    # start_auto_tracking()


    


    # chassis.initialize(Pose(45.2, 91.7, 135))
    # chassis.start_localization()
    # chassis.set_brake_mode(vex.BrakeType.HOLD)
    # path = Path([CubicBezierCurve(Pose(45.2, 91.7), Pose(23.070128876640915, 113.19258628656385, 0), Pose(20.37153049920045, 117.4535310930488, 0), Pose(6.961348729704847, 116.97228226568247, 0), 100, 0.1)])
    # chassis.follow(path,
    #     look_ahead=10.0,
    #     look_ahead_scale=0.09,
    #     min_speed=20,
    #     timeout=2000, reverse=False,
    #     in_motion_chain=True,
    #     events=[]
    # )
    
    # # descore.extend()
    # chassis.drive_for_time(45, 1300)
    # chassis.drive_for_time(55, 800)

    # chassis.move_to_pose(Pose(48, 12), 100)
    # intake.low_vel_long_goal()
    # vex.wait(1500, vex.MSEC)
    # intake.stop_intake()
    # intake.stop_intake()
    # chassis.shake()
    # vex.wait(300)
    # autoSelector.run_selected_auto()
    # intake.score_long_goal()
    # chassis.clear_park_zone()
    # chassis.exit_park_zone()
    # chassis.turn_to_heading(0, 100, 200, 20, angular_early_exit_range=0)
    # lethread = vex.Thread(intake.score_low_goal)
    # vex.wait(2300)
    # chassis.drive_for_time(25, 150)
    # vex.wait(100)
    # chassis.drive_for_time(-30, 400)
    # autoSelector.run_selected_auto()
    # chassis.clear_other_park_zone()
    # skills()
    # lethread = vex.Thread(intake.score_high_goal_skills)
    # intake_thread = vex.Thread(intake.experimental_high_goal_skills)
    # intake_sorter.wait_until_color(vex.Color.BLUE, 4500)
    # intake.stop_intake()
    # intake.keep_high_goal()
    # vex.wait(350)
    # descore.extend()
    # vex.wait(250)
    # chassis.drive_for_time(40, 250)
    # descore.retract()
    # vex.wait(100)
    # descore.extend()
    # chassis.drive_for_time(40, 100)
    # intake.score_long_goal()
    # chassis.drive_for_time(80, 200)

    
    # 

    # autoSelector.run_selected_auto()
    # bezier_1 = CubicBezierCurve(Pose(0, 0, 0), Pose(20, 0, 0), Pose(30, 16, 0), Pose(30, 24, 0), 80)
    # bezier_2 = CubicBezierCurve(Pose(36.9, 23.4, 0), Pose(67.15, 27.1, 0), Pose(63.9, 14.45, 0), Pose(40, 28, 0), 60)
    # the_path = Path([bezier_1])

    # #lin k value: ~100
    # #Inv kvalue:
    # chassis.follow(the_path, 10, 15)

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

    # chassis.move_to_pose(Pose(48, 0, 0), 100, timeout=1000,
    # events=[MotionEvent(lambda: scraper.extend(), Pose(10, 0, 0)), 
    #         MotionEvent(lambda: scraper.retract(), Pose(30, 0, 0))])

    # chassis.move_to_pose(Pose(15, 11.5), 100, timeout=1000, reverse=True, in_motion_chain=True, min_speed=30)
    # chassis.move_to_pose(Pose(80, 10.5), 100, timeout=1000, reverse=True, in_motion_chain=True, min_speed=30)
    # chassis.turn_to_heading(0, 100, timeout=1000, lock_side=vex.LEFT)
    # chassis.move_to_pose(Pose(77, -2), 100, timeout=1000, reverse=True)

    print('Total time: ' + str(timer.time(vex.SECONDS) - start_time) + ' seconds')
    vex.wait(1000, vex.MSEC)
    run_opcontrol = True
    chassis.set_brake_mode(vex.BrakeType.COAST)

controller.buttonUp.pressed(toggle_alliance_color)
controller.buttonLeft.pressed(autonomous)
controller.buttonRight.pressed(start_auto_tracking)
controller.buttonDown.pressed(intake_lift.toggle)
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


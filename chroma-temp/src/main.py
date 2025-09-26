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
from hal.imu import Imu
from mcl import MCL, Lidar, DistanceSensor
from motion_control import MotionControl, PID
from hal.drivetrain import DriveWrapper
from chassis import Chassis
import math
from helpers import angle_difference
from gui import GUI, InfoBox

#subsystems
from subsystems.intake import Intake
from subsystems.blocker import Blocker
from subsystems.scraper import Scraper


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

lidar = Lidar(
    distance_sensors=[
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT7), pose_offset=Pose(6.6, -2.7, 0)),
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT8), pose_offset=Pose(4.25, 5, 90)),
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT9), pose_offset=Pose(-3.75, -3.125, 180)),
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT10), pose_offset=Pose(4.25, -5, 270))
        ]
)
mcl = MCL(lidar, Pose(0, 0, 0))

localization = Localization(odometry=odometry, imu=imu, mcl=mcl)

#motion control
linear_pid = PID(2.5, 0.15, 0, 5)
horizontal_pid = PID(2, 0, 0)
angular_pid = PID(0.7, 0.002, 20)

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
blocker = Blocker(
    left_wing=vex.DigitalOut(brain.three_wire_port.b),
    right_wing=vex.DigitalOut(brain.three_wire_port.c))

#Scraper
scraper = Scraper(
    piston=vex.DigitalOut(brain.three_wire_port.a))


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

def log_mcl_info():
    previous_theta = imu.heading()
    while True:
        current_theta = imu.heading()
        odom_gain = odometry.get_global_frame_gain_vector(previous_theta, current_theta)
        lidar.update()
        distances = mcl.lidar.get_distances()
        print("{distances: " + str(distances) + ", odom_gain: " + str({"x": odom_gain.x, "y": odom_gain.y}) + ", imu_heading: " + str(imu.heading()) + "}")

        previous_theta = current_theta
        vex.wait(20, vex.MSEC)

gui.add_to_render(InfoBox("X", (0, 1), lambda: chassis.get_pose().x, gui), "posex")
gui.add_to_render(InfoBox("Y", (0, 2), lambda: chassis.get_pose().y, gui), "posey")
gui.add_to_render(InfoBox("Heading", (0, 3), lambda: chassis.get_pose().heading, gui), "poseheading")

localization_logger = vex.Thread(localization_log)
# mcl_logger = vex.Thread(log_mcl_info)
opcontrol_thread = vex.Thread(op_control)
# err_logging = vex.Thread(log_distance_to_pt)

class AutoMacros:
    def left_7_long_goal(self):
        chassis.initialize(Pose(21 + 3/8, 55, 0))
        chassis.start_only_odometry()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(40, 48, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 45, 0), 40)
        chassis.turn_to_heading(225, 100)
        chassis.move_to_pose(Pose(30, 28, 0), 100)
        scraper.toggle()
        chassis.move_to_pose(Pose(15, 24, 180), 50, 3000)
        chassis.drive_for_time(10, 1500)
        intake.stop_intake()
        blocker.extend()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(45, 26, 0), 100, timeout=1200)
        intake.score_long_goal()
    
    def right_7_long_goal(self):
        #reflect over y=72
        chassis.initialize(Pose(21 + 3/8, 89, 0))
        chassis.start_only_odometry()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        intake.score_long_goal()
        chassis.move_to_pose(Pose(40, 96, 0), 100, in_motion_chain=True)
        chassis.move_to_pose(Pose(48, 98, 0), 40)
        chassis.turn_to_heading(135, 100)
        chassis.move_to_pose(Pose(30, 115, 0), 100)
        scraper.toggle()
        chassis.move_to_pose(Pose(15, 117, 180), 50, 3000)
        chassis.drive_for_time(10, 1500)
        intake.stop_intake()
        blocker.extend()
        vex.wait(1000, vex.MSEC)
        chassis.move_to_pose(Pose(45, 118, 0), 100, timeout=1200)
        intake.score_long_goal()

    def skills(self):
        chassis.initialize(Pose(15.5, 55.5, 270))
        chassis.start_localization()
        chassis.set_brake_mode(vex.BrakeType.HOLD)

        chassis.move_to_pose(Pose(30, 27, 0), 100)
        scraper.toggle()
        intake.score_long_goal()
        chassis.turn_to_heading(180, 100)
        chassis.move_to_pose(Pose(11, 24, 180), 50, 4000)
        chassis.drive_for_time(15, 6000)
        intake.stop_intake()
        chassis.move_to_pose(Pose(45, 26, 0), 100, timeout=1200)

autoMacro = AutoMacros()
    
    

    

def autonomous():
    opcontrol_thread.stop()
    autoMacro.skills()



#intake bindings
controller.buttonR1.pressed(intake.toggle_long_goal)
controller.buttonL1.pressed(intake.toggle_high_goal)
controller.buttonL2.pressed(intake.toggle_low_goal)
controller.buttonR2.pressed(blocker.toggle)
controller.buttonA.pressed(scraper.toggle)

#debug
controller.buttonB.pressed(autonomous)


# controller.buttonB.pressed(autonomous)


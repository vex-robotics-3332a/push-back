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

#subsystems
from subsystems.intake import Intake
from subsystems.blocker import Blocker
from subsystems.scraper import Scraper


# configuration
brain=vex.Brain()
controller=vex.Controller()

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

drivetrain_tracker = DriveTracker(
    motors=(left_motor_a, left_motor_b, left_motor_c, right_motor_a, right_motor_b, right_motor_c),
    gear_ratio=36/48)

linear_tracker = TrackingWheel(
    encoder=drivetrain_tracker,
    wheel_diameter=2.75,
    offset=0)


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
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT9), pose_offset=Pose(-3.75, 3.125, 180)),
        DistanceSensor(sensor=vex.Distance(vex.Ports.PORT10), pose_offset=Pose(4.25, -5, 270))
        ]
)
mcl = MCL(lidar, Pose(0, 0, 0))

localization = Localization(odometry=odometry, imu=imu, mcl=mcl)

#motion control
linear_pid = PID(5, 0.001, 10, 20)
horizontal_pid = PID(2, 0, 0)
angular_pid = PID(2, 0, 10)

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


chassis.initialize(Pose(24, 48, 0))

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
    update_thread = vex.Thread(mcl.lidar.update_thread)
    while True:
        current_theta = imu.heading()
        odom_gain = odometry.get_global_frame_gain_vector(previous_theta, current_theta)
        distances = mcl.lidar.get_distances()
        print("{distances: " + str(distances) + ", odom_gain: " + str({"x": odom_gain.x, "y": odom_gain.y}) + ", imu_heading: " + str(imu.heading()) + "}")

        previous_theta = current_theta
        vex.wait(20, vex.MSEC)

def autonomous():
    chassis.move_to_pose(Pose(48, 0, 0), 100)


brain.screen.print("PRTS intializing...")
localization_thread = vex.Thread(chassis.localization.localization_task)
# localization_logger = vex.Thread(localization_log)
# mcl_logger = vex.Thread(log_mcl_info)
opcontrol_thread = vex.Thread(op_control)
# err_logging = vex.Thread(log_distance_to_pt)

#intake bindings
controller.buttonR1.pressed(intake.toggle_long_goal)
controller.buttonL1.pressed(intake.toggle_high_goal)
controller.buttonL2.pressed(intake.toggle_low_goal)
controller.buttonR2.pressed(blocker.toggle)
controller.buttonA.pressed(scraper.toggle)


# controller.buttonB.pressed(autonomous)


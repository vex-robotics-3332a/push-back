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
from odom import Odometry, TrackingWheel
from localization import Localization
from helpers import Pose
from hal.imu import Imu
from motion_control import MotionControl, PID
from hal.drivetrain import DriveWrapper
from chassis import Chassis
import math
from helpers import angle_difference


# configuration
brain=vex.Brain()
controller=vex.Controller()

#Drivewrapper setup

left_motor_a = vex.Motor(vex.Ports.PORT14 , vex.GearSetting.RATIO_6_1, True)
left_motor_b = vex.Motor(vex.Ports.PORT15, vex.GearSetting.RATIO_6_1, True)
left_motor_c = vex.Motor(vex.Ports.PORT16, vex.GearSetting.RATIO_6_1, False)

right_motor_a = vex.Motor(vex.Ports.PORT13, vex.GearSetting.RATIO_6_1, False)
right_motor_b = vex.Motor(vex.Ports.PORT11, vex.GearSetting.RATIO_6_1, False)
right_motor_c = vex.Motor(vex.Ports.PORT12, vex.GearSetting.RATIO_6_1, True) 

drivetrain = DriveWrapper(
                        left_motor_group=(left_motor_a, left_motor_b, left_motor_c),
                        right_motor_group=(right_motor_a, right_motor_b, right_motor_c),
                        wheel_diameter=2.75,
                        gear_ratio=36/48,
                        linear_axis_joystick=controller.axis3,
                        angular_axis_joystick=controller.axis1,
                        brake_mode=vex.BrakeType.HOLD)

#Localization setup configuration
imu = Imu(vex.Inertial(vex.Ports.PORT2))

linear_tracking_wheel = TrackingWheel(
    encoder=vex.Rotation(vex.Ports.PORT18),
    wheel_diameter=2,
    offset=0)
horizontal_tracking_wheel = TrackingWheel(
    encoder=vex.Rotation(vex.Ports.PORT17),
    wheel_diameter=2,
    offset=0)


odometry = Odometry(
    linear_tracker=linear_tracking_wheel,
    horizontal_tracker=horizontal_tracking_wheel)

localization = Localization(odometry=odometry, imu=imu)

#motion control
linear_pid = PID(5, 0, 0.3, 20)
horizontal_pid = PID(0.001, 0, 0)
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


chassis.initialize(Pose(0, 0, 0))

def localization_log():
    while True:
        print(chassis.localization.pose)
        vex.wait(500, vex.MSEC)

def op_control():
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

def log_queen_err():
    while True:
        current_pose = chassis.localization.pose
        desired_pose = Pose(24, 0, 0)
        angle_to_pose = math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x))
        current_angle = current_pose.heading
        delta = angle_difference(current_angle, angle_to_pose)
        horz_err = math.tan()
        print("delta: " + str(delta))
        vex.wait(100, vex.MSEC)
 
def autonomous():
    chassis.queen_move_to_pose(Pose(72, 0, 0), 100)


brain.screen.print("Hello V5, localization starting...")
localization_thread = vex.Thread(chassis.localization.localization_task)
# err_logging = vex.Thread(log_queen_err)


controller.buttonB.pressed(autonomous)


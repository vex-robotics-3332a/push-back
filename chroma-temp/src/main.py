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
from hal.drivetrain import DriveWrapper


# configuration
brain=vex.Brain()
controller=vex.Controller()

#Drivewrapper setup

left_motor_a = vex.Motor(vex.Ports.PORT14 , vex.GearSetting.RATIO_6_1, True)
left_motor_b = vex.Motor(vex.Ports.PORT15, vex.GearSetting.RATIO_6_1, True)
left_motor_c = vex.Motor(vex.Ports.PORT16, vex.GearSetting.RATIO_6_1, False)
left_motor_group = vex.MotorGroup(left_motor_a, left_motor_b, left_motor_c)
right_motor_a = vex.Motor(vex.Ports.PORT13, vex.GearSetting.RATIO_6_1, False)
right_motor_b = vex.Motor(vex.Ports.PORT11, vex.GearSetting.RATIO_6_1, False)
right_motor_c = vex.Motor(vex.Ports.PORT12, vex.GearSetting.RATIO_6_1, True) 
right_motor_group = vex.MotorGroup(right_motor_a, right_motor_b, right_motor_c)
drivetrain = DriveWrapper(
                        left_motor_group=left_motor_group,
                        right_motor_group=right_motor_group,
                        wheel_diameter=2.75,
                        gear_ratio=36/48,
                        linear_axis_joystick=controller.axis3,
                        angular_axis_joystick=controller.axis1,
                        brake_mode=vex.BrakeType.COAST)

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
localization.initialize(Pose(0, 0, 0), True)

def localization_log():
    while True:
        print(localization.pose)
        vex.wait(500, vex.MSEC)

brain.screen.print("Hello V5, starting localization test...")
localization_thread = vex.Thread(localization.localization_task)
brain.screen.set_cursor(2, 1)
brain.screen.print("Starting logging task...")
logging_task = vex.Thread(localization_log)
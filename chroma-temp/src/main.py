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
from autonomous import Localization, Pose
from hal.imu import Imu
import random


# configuration
brain=vex.Brain()

#Odometry setup configuration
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
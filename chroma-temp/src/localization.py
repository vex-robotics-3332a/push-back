from odom import TrackingWheels, TrackingWheel
from hal.imu import Imu
from helpers import Pose, angle_difference
import vex
import gc
import math


class Localization:
    def __init__(self, odometry, imu):
        self.odometry = odometry
        self.imu = imu
        self.pose = Pose(0, 0, 0)

        self.min_gain = 0.1

        self.benchmark_timer = vex.Timer()
        #include lidar at some point
    
    def set_pose(self, pose):
        self.pose.set(pose.x, pose.y, pose.heading)
        self.imu.set_heading(pose.heading)

    def initialize(self, pose, reset_encoders=True):
        self.set_pose(pose)
        if reset_encoders:
            self.odometry.reset_encoders()
    
    def odometry_task(self):
        previous_theta = self.imu.heading()
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)
            self.pose += Pose(odom_gain.x, odom_gain.y, 0)
            self.pose.heading = current_theta
            self.pose.heading = current_theta
            previous_theta = current_theta
            vex.wait(10, vex.MSEC)
    
    def start(self):
        odom_thread = vex.Thread(self.odometry_task)
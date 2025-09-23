from odom import TrackingWheels, TrackingWheel
from hal.imu import Imu
from helpers import Pose, angle_difference
from mcl import MCL, get_particle_weight, gaussian
import vex
import math


class Localization:
    def __init__(self, odometry, imu, mcl: MCL):
        self.odometry = odometry
        self.imu = imu
        self.pose = Pose(0, 0, 0)
        # Maintain a separate odometry-integrated pose for motion deltas
        self.odom_pose = Pose(0, 0, 0)
        self.mcl = mcl

        self.is_running_only_odometry = False
        self.min_gain = 0.1
        #include lidar at some point
    
    def set_pose(self, pose):
        self.pose.set(pose.x, pose.y, pose.heading)
        self.imu.set_heading(pose.heading)
        self.odom_pose.set(pose.x, pose.y, pose.heading)

    def initialize(self, pose, reset_encoders=True):
        self.set_pose(pose)
        self.mcl.update_starting_pose(pose)
        if reset_encoders:
            self.odometry.reset_encoders()

    def localization_task(self):
        previous_theta = self.pose.heading
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)

            self.mcl.update_particles(Pose(odom_gain.x, odom_gain.y, 0), current_theta)
            self.mcl.resample(current_theta)

            self.pose = self.mcl.get_average_pose()
            previous_theta = current_theta
            
            vex.wait(10, vex.MSEC)
        

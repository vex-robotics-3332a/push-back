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
        self.mcl.update_starting_pose(pose)

    def initialize(self, pose, reset_encoders=True):
        self.set_pose(pose)
        self.mcl.update_starting_pose(pose)
        if reset_encoders:
            self.odometry.reset_encoders()
    
    def odometry_task(self):
        previous_theta = self.imu.heading()
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)
            self.odom_pose += Pose(odom_gain.x, odom_gain.y, 0)
            self.odom_pose.heading = current_theta
            self.pose.heading = current_theta
            previous_theta = current_theta
            if self.is_running_only_odometry:
                self.pose = self.odom_pose
            vex.wait(10, vex.MSEC)


    def mcl_task(self):
        previous_odom_pose = self.odom_pose
        while True:
            current_odom_pose = self.odom_pose
            delta_odom_pose = current_odom_pose - previous_odom_pose
            previous_odom_pose = current_odom_pose
            imu_heading = self.imu.heading()

            self.mcl.update_particles(delta_odom_pose, imu_heading)
            self.mcl.resample(imu_heading)

            self.pose = self.mcl.get_average_pose()
            self.pose.heading = imu_heading
            vex.wait(10, vex.MSEC)
    
    def mcl2_task(self):
        previous_odom_pose = self.odom_pose
        while True:
            current_odom_pose = self.odom_pose
            delta_odom_pose = current_odom_pose - previous_odom_pose
            previous_odom_pose = current_odom_pose
            imu_heading = self.imu.heading()
        
            self.mcl.update(delta_odom_pose)

            self.pose = self.mcl.get_average_pose()
            self.pose.heading = imu_heading
            vex.wait(10, vex.MSEC)
        
    def start(self):
        self.is_running_only_odometry = False
        odom_thread = vex.Thread(self.odometry_task)
        localization_thread = vex.Thread(self.mcl_task)
    
    def start_only_odometry(self):
        self.is_running_only_odometry = True
        odom_thread = vex.Thread(self.odometry_task)
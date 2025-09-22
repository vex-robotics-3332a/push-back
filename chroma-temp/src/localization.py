from odom import TrackingWheels, TrackingWheel
from hal.imu import Imu
from helpers import Pose, angle_difference
from mcl import MCL
import vex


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
    
    def odometry_task(self):
        previous_theta = self.imu.heading()
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)

            # Update odometry-only pose; MCL pose is updated in mcl_task
            self.odom_pose += Pose(odom_gain.x, odom_gain.y, 0)
            self.odom_pose.heading = self.imu.heading()
            previous_theta = current_theta

            if self.is_running_only_odometry:
                self.pose = self.odom_pose
            # vex.wait(10, vex.MSEC)

    def mcl_task(self):
        mcl_timer = vex.Timer()
        # Snapshot of odometry pose for delta computation
        previous_odom = Pose(self.odom_pose.x, self.odom_pose.y, self.odom_pose.heading)
        loop_time = 30
        # Start lidar sensor polling thread once
        vex.Thread(self.mcl.lidar.update_thread)
        while True:
            # Compute motion delta from odometry-only pose to avoid feedback from MCL
            current_odom = Pose(self.odom_pose.x, self.odom_pose.y, self.odom_pose.heading)
            gain = current_odom - previous_odom
            
            start_time = mcl_timer.time(vex.MSEC)
            if gain.x > self.min_gain or gain.y > self.min_gain:
                self.mcl.update_particles(Pose(gain.x, gain.y, 0), self.imu.heading())
            self.mcl.resample(self.imu.heading())
            end_time = mcl_timer.time(vex.MSEC)
            
            rem = loop_time - (end_time - start_time)
            if rem > 0:
                # vex.wait(rem, vex.MSEC)
                pass
            
            self.pose = self.mcl.get_average_pose()
            previous_odom = current_odom




    def start_only_odometry(self):
        self.is_running_only_odometry = True
        odom_thread = vex.Thread(self.odometry_task)

    def start(self):
        self.is_running_only_odometry = False
        odom_thread = vex.Thread(self.odometry_task)
        mcl_thread = vex.Thread(self.mcl_task)
       
from odom import Odometry, TrackingWheel
from hal.imu import Imu
from helpers import Pose
from mcl import MCL
import vex


class Localization:
    def __init__(self, odometry, imu, lidar):
        self.odometry = odometry
        self.imu = imu
        self.pose = Pose(0, 0, 0)
        self.lidar = lidar
        #include lidar at some point
    
    def set_pose(self, pose):
        self.pose.set(pose.x, pose.y, pose.heading)

    def initialize(self, pose, reset_encoders=True):
        self.set_pose(pose)
        if reset_encoders:
            self.odometry.reset_encoders()

    def localization_task(self):
        previous_theta = self.pose.heading
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)
            self.pose = self.pose + Pose(odom_gain.x, odom_gain.y, 0)
            previous_theta = current_theta

            vex.wait(10, vex.MSEC)
        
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
        self.mcl = mcl
        #include lidar at some point
    
    def set_pose(self, pose):
        self.pose.set(pose.x, pose.y, pose.heading)

    def initialize(self, pose, reset_encoders=True):
        self.set_pose(pose)
        self.mcl.update_starting_pose(pose)
        if reset_encoders:
            self.odometry.reset_encoders()

    def localization_task(self):
        localization_benchmark_timer = vex.Timer()
        previous_theta = self.pose.heading
        while True:
            current_theta = self.imu.heading()
            odom_gain = self.odometry.get_global_frame_gain_vector(previous_theta, current_theta)
            self.mcl.update_particles(Pose(odom_gain.x, odom_gain.y, 0), current_theta)
            start_time = localization_benchmark_timer.time(vex.MSEC)
            self.mcl.resample(current_theta)
            end_time = localization_benchmark_timer.time(vex.MSEC)  
               
            self.pose = self.mcl.get_average_pose()
            previous_theta = current_theta
       
            print('time: ' + str(end_time - start_time))
        
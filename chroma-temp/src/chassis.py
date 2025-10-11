from localization import Localization
from motion_control import MotionControl
from hal.drivetrain import DriveWrapper
from helpers import angle_difference
import vex

class Chassis:
    def __init__(self, drive_wrapper: DriveWrapper, localization: Localization, motion_control: MotionControl) -> None:
        self.drive_wrapper = drive_wrapper
        self.localization = localization
        self.motion_control = motion_control
        self.localization_task_started = False
        self.linear_early_exit_range = 1.5
        self.angular_early_exit_range = 2
        self.angular_clamp_distance = 5
    
    def get_pose(self):
        return self.localization.pose

    def initialize(self, pose):
        self.localization.initialize(pose, True)
    
    def start_only_odometry(self):
        self.localization.start_only_odometry()

    def start_localization(self):
        self.localization.start()
    
    def set_brake_mode(self, brake_mode):
        self.drive_wrapper.set_brake_mode(brake_mode)
    
    def op_control(self):
        self.drive_wrapper.op_control()
    
    # def move_to_pose(self, desired_pose, speed):
    #     #100% doesn't work right now LMAO
    #     #fuckin budget ramsete ahh code
    # 
    #     self.motion_control.reset_pid()
    #     current_speed = 0
    #     robot_pose = self.localization.pose
    #     error = self.motion_control.get_local_error(robot_pose, desired_pose)
    #     intial_pose = robot_pose
    #     while abs(error.x) > 0.5 and abs(error.y) > 0.5: 
    #         error = self.motion_control.get_local_error(intial_pose, desired_pose)
    #         robot_pose = self.localization.pose
    #         motion_vector = self.motion_control.get_linear_motion_vector(speed, current_speed, robot_pose, desired_pose)
    #         # print("Horizontal_error: " + str(self.motion_control.get_local_error(robot_pose, desired_pose).y))
    #         linear_speed = motion_vector.x
    #         horizontal_speed = motion_vector.y
    #         self.drive_wrapper.spin_left(linear_speed - horizontal_speed)
    #         self.drive_wrapper.spin_right(linear_speed + horizontal_speed)
    #         vex.wait(10, vex.MSEC)
        
    #     self.drive_wrapper.stop_left()
    #     self.drive_wrapper.stop_right()

    def turn_to_heading(self, heading, speed):
        self.motion_control.reset_pid()
        error = angle_difference(self.localization.pose.heading, heading)
        while abs(error) > self.angular_early_exit_range:
            error = angle_difference(self.localization.pose.heading, heading)
            # print("Error: " + str(error))
            angular_speed = self.motion_control.get_angular_power(speed, self.localization.pose.heading, heading)
            self.drive_wrapper.spin_left(-angular_speed)
            self.drive_wrapper.spin_right(angular_speed)
            vex.wait(10, vex.MSEC)
        print('Turn to heading complete')
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def drive_for_time(self, speed, time):
        time_timer = vex.Timer()
        self.drive_wrapper.spin_left(speed)
        self.drive_wrapper.spin_right(speed)
        while time_timer.time(vex.MSEC) < time:
            vex.wait(10, vex.MSEC)
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def move_to_pose(self, desired_pose, speed, timeout=1e16, in_motion_chain=False):
        timeout_timer = vex.Timer()
        self.motion_control.reset_pid()
        robot_pose = self.localization.pose
        error = self.motion_control.get_signed_distance(robot_pose, desired_pose)
        inital_error_sign = error/abs(error)
        error_sign = inital_error_sign

        while error_sign == inital_error_sign:
            error_sign = error/abs(error)
            if timeout_timer.time(vex.MSEC) > timeout:
                break

            robot_pose = self.localization.pose
            error = self.motion_control.get_signed_distance(robot_pose, desired_pose)
            motion_vector = self.motion_control.get_linear_motion(speed, robot_pose, desired_pose)
            linear_speed = motion_vector.x
            horizontal_speed = motion_vector.y * error_sign

            if abs(error) < self.angular_clamp_distance:
                horizontal_speed = 0
            self.drive_wrapper.spin_left(linear_speed - horizontal_speed)
            self.drive_wrapper.spin_right(linear_speed + horizontal_speed)
            vex.wait(10, vex.MSEC)
        if not in_motion_chain:
            self.drive_wrapper.stop_left()
            self.drive_wrapper.stop_right()
        
        
        
        

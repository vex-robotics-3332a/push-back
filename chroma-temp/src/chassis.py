from localization import Localization
from motion_control import MotionControl
from hal.drivetrain import DriveWrapper
import vex

class Chassis:
    def __init__(self, drive_wrapper: DriveWrapper, localization: Localization, motion_control: MotionControl) -> None:
        self.drive_wrapper = drive_wrapper
        self.localization = localization
        self.motion_control = motion_control
        self.localization_task_started = False
        self.early_exit_range = 1

    def initialize(self, pose):
        self.localization.initialize(pose, True)
    
    def localization_task(self):
        self.localization.localization_task()
    
    def set_brake_mode(self, brake_mode):
        self.drive_wrapper.set_brake_mode(brake_mode)
    
    def op_control(self):
        self.drive_wrapper.op_control()
    
    # def move_to_pose(self, desired_pose, speed):
    #     #100% doesn't work right now LMAO
    #     #fukin budget ramsete ahh code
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
    
    def move_to_pose(self, desired_pose, speed):
        self.motion_control.reset_pid()
        robot_pose = self.localization.pose
        error = self.motion_control.get_signed_distance(robot_pose, desired_pose)
        inital_error_sign = error/abs(error)
        while (error - self.early_exit_range) / abs(error - self.early_exit_range) == inital_error_sign: 
            robot_pose = self.localization.pose
            error = self.motion_control.get_signed_distance(robot_pose, desired_pose)
            motion_vector = self.motion_control.get_linear_motion(speed, robot_pose, desired_pose)
            linear_speed = motion_vector.x
            horizontal_speed = motion_vector.y
            self.drive_wrapper.spin_left(linear_speed - horizontal_speed)
            self.drive_wrapper.spin_right(linear_speed + horizontal_speed)
            vex.wait(10, vex.MSEC)    
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
        
        
        
        

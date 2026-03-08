from localization import Localization
from main import distance_sensor_0
from motion_control import MotionControl
from hal.drivetrain import DriveWrapper
from helpers import CartesianVector, angle_difference, Pose
import vex
import math
from path_planning import Path

class Chassis:
    def __init__(self, drive_wrapper: DriveWrapper, localization: Localization, motion_control: MotionControl) -> None:
        self.drive_wrapper = drive_wrapper
        self.localization = localization
        self.motion_control = motion_control
        self.localization_task_started = False
        self.linear_early_exit_range = 1
        self.angular_early_exit_range = 5
        self.angular_clamp_distance = 7
        self.max_clamped_speed = 0
        self.drive_rate_per_second = 48

    
    def get_pose(self):
        return self.localization.pose
    
    def set_pose(self, pose):
        self.localization.pose = pose
    
    def distance_reset(self, distance_sensor, wall):
        pose = self.get_pose()
        attempts = 10
        while attempts > 0:
            if pose == Pose(-1, -1, -1):
                pose = self.get_pose()
                attempts -= 1
            else:
                break
            vex.wait(10)
        if attempts != 0:
            self.set_pose(distance_sensor.get_pose(pose.heading, wall, pose))

    def track_along_wall(self, distance_sensor, wall):
        while True:
            self.distance_reset(distance_sensor, wall)
            vex.wait(10, vex.MSEC)

    def initialize(self, pose):
        self.localization.initialize(pose, True)

    def start_localization(self):
        self.localization.start()
    
    def set_brake_mode(self, brake_mode):
        self.drive_wrapper.set_brake_mode(brake_mode)
    
    def op_control(self):
        self.drive_wrapper.op_control()

    def turn_to_heading(self, heading, speed, timeout=1000, lock_side=None):
        self.motion_control.reset_pid()
        error = angle_difference(self.localization.pose.heading, heading)
        timer = vex.Timer()
        start_time = timer.time(vex.MSEC)

        previous_vel = (abs(self.drive_wrapper.get_left_velocity()) + abs(self.drive_wrapper.get_right_velocity())) / 2
        #if the previous velocity was a turn then this ensures it won't be 0
        self.motion_control.angular_pid.set_inital_output_power(previous_vel)


        while abs(error) > self.angular_early_exit_range:
            if (timer.time(vex.MSEC) - start_time) > timeout:
                break
            error = angle_difference(self.localization.pose.heading, heading)
            angular_speed = self.motion_control.get_angular_power(speed, self.localization.pose.heading, heading)
            if lock_side == None:
                self.drive_wrapper.spin_left_v(-angular_speed)
                self.drive_wrapper.spin_right_v(angular_speed)
            if lock_side == vex.LEFT:
                self.drive_wrapper.spin_right_v(angular_speed * 2)
                self.drive_wrapper.stop_left()
            if lock_side == vex.RIGHT:
                self.drive_wrapper.spin_left_v(-angular_speed * 2)
                self.drive_wrapper.stop_right()
            vex.wait(10, vex.MSEC)
        print('Turn to heading complete')
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def stop(self):
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def drive_for_time(self, speed, time, stop=True):
        time_timer = vex.Timer()
        self.drive_wrapper.spin_left_v(speed)
        self.drive_wrapper.spin_right_v(speed)
        while time_timer.time(vex.MSEC) < time:
            vex.wait(10, vex.MSEC)
        if stop:
            self.drive_wrapper.stop_left()
            self.drive_wrapper.stop_right()
    
    def arc_for_time(self, speed_l, speed_r, time):
        time_timer = vex.Timer()
        self.drive_wrapper.spin_left_v(speed_l)
        self.drive_wrapper.spin_right_v(speed_r)
        while time_timer.time(vex.MSEC) < time:
            vex.wait(10, vex.MSEC)
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()

    def move_to_arced_pose(self, desired_pose, speed, reverse = False, timeout=None, in_motion_chain=False):
        timeout_timer = vex.Timer()
        self.motion_control.reset_pid()
        robot_pose = self.localization.pose
        error = robot_pose.signed_distance_to(desired_pose)
        initial_error = error
        if timeout != None:
            autoTimeout = timeout
        else:
            autoTimeout = abs(error)/self.drive_rate_per_second * 2 * 1000

        has_reached_max_speed = False
        initial_angle = math.degrees(math.atan2(desired_pose.y - robot_pose.y, desired_pose.x - robot_pose.x))
        while timeout_timer.time(vex.MSEC) < autoTimeout:

            #Please test new exit condition @home
            rel_vec = CartesianVector(robot_pose.x - desired_pose.x, robot_pose.y - desired_pose.y).rotate(-initial_angle)
            if rel_vec.x + self.linear_early_exit_range >= 0:
                print("rel_vec y: " + str(rel_vec.y))
                break

            robot_pose = self.localization.pose
            error = robot_pose.signed_distance_to(desired_pose)
            motion_vector = self.motion_control.get_arced_motion(speed, robot_pose, desired_pose, reverse)

            linear_speed = motion_vector.x
            horizontal_speed = motion_vector.y
                    
            if abs(error) < self.angular_clamp_distance:
                horizontal_speed = self.motion_control.clamp(self.max_clamped_speed, horizontal_speed)

            if in_motion_chain and abs(error) > abs(initial_error/3):
                #if it's in a motion chain, any good PID should reach max speed at ~a third of the way. Stops PID from scaling down
                linear_speed = -speed if reverse else speed

            self.drive_wrapper.spin_left_v(linear_speed - horizontal_speed)
            self.drive_wrapper.spin_right_v(linear_speed + horizontal_speed)
            vex.wait(10, vex.MSEC)

        if not in_motion_chain:
            self.drive_wrapper.stop_left()
            self.drive_wrapper.stop_right()
        
    
    def move_to_pose(self, desired_pose, speed, reverse = False, timeout=None, in_motion_chain=None, min_speed=0, events=[]):
        print("started driving to " + str(desired_pose))
        timeout_timer = vex.Timer()
        self.motion_control.reset_pid()
        robot_pose = self.localization.pose
        starting_pose = robot_pose
        error = robot_pose.signed_distance_to(desired_pose)
        inital_error = error

        if in_motion_chain:
            previous_vel = (self.drive_wrapper.get_left_velocity() + self.drive_wrapper.get_right_velocity())/2
            self.motion_control.linear_pid.set_inital_output_power(previous_vel)
            print("previous power: " + str(previous_vel))

        if timeout != None:
            autoTimeout = timeout
        else:
            autoTimeout = abs(error)/self.drive_rate_per_second * 2 * 1000

        initial_angle = math.degrees(math.atan2(desired_pose.y - robot_pose.y, desired_pose.x - robot_pose.x))
        while timeout_timer.time(vex.MSEC) < autoTimeout:

            #exit condition
            rel_vec = CartesianVector(robot_pose.x - desired_pose.x, robot_pose.y - desired_pose.y).rotate(-initial_angle)
            if rel_vec.x + self.linear_early_exit_range >= 0:
                break

            #grabbing distances
            robot_pose = self.localization.pose
            error = robot_pose.signed_distance_to(desired_pose)

            #grabbing speeds
            motion_vector = self.motion_control.get_linear_motion(speed, robot_pose, desired_pose, reverse)
            linear_speed = motion_vector.x
            horizontal_speed = motion_vector.y

            
            #angular clamp
            if abs(error) < self.angular_clamp_distance:
                horizontal_speed = self.motion_control.clamp(self.max_clamped_speed, horizontal_speed)

            if in_motion_chain and abs(error) < abs(inital_error/2) and abs(linear_speed) < abs(min_speed):
                linear_speed = min_speed * linear_speed/abs(linear_speed)

            #angular clamp
            self.drive_wrapper.spin_left_v(linear_speed - horizontal_speed)
            self.drive_wrapper.spin_right_v(linear_speed + horizontal_speed)
            vex.wait(10, vex.MSEC)

            if len(events) != 0:
                for event in events:
                    event.run(robot_pose, starting_pose)

        if not in_motion_chain:
            self.drive_wrapper.stop_left()
            self.drive_wrapper.stop_right()
        
        for event in events:
            if not event.has_run:
                event.force_run()
                event.has_run = True
        
        print("exited driving to " + str(desired_pose))
    
    def _calculate_carrot_pose(self, carrot_lead, distance, desired_pose):
        x_off = math.cos(math.radians(desired_pose.heading)) * carrot_lead
        y_off = math.sin(math.radians(desired_pose.heading)) * carrot_lead
        return Pose(desired_pose.x - x_off, desired_pose.y - y_off)
    
    def boomerang(self, desired_pose, speed,  carrot_lead, snap_distance=7, reverse=False, timeout=None, in_motion_chain=False):
        #this shit does not work lmao
        print("Boomerang'ing to: " + str(desired_pose))
        self.motion_control.reset_pid()
        timeout_timer = vex.Timer()
        robot_pose = self.localization.pose
        distance_to_desired_pose = robot_pose.signed_distance_to(desired_pose)
        carrot_pose = self._calculate_carrot_pose(carrot_lead, distance_to_desired_pose, desired_pose)

        if timeout != None:
            autoTimeout = timeout
        else:
            autoTimeout = abs(distance_to_desired_pose)/self.drive_rate_per_second * 2 * 1000
        
        while timeout_timer.time(vex.MSEC) < autoTimeout:
            #Grabbing distances
            robot_pose = self.localization.pose
            distance_to_desired_pose = robot_pose.signed_distance_to(desired_pose)
            distance_to_carrot_pose = robot_pose.signed_distance_to(carrot_pose)
            print("carrot pose: " + str(carrot_pose))

            #grabbing speeds
            # Use abs() for distance checks to avoid negative distance weirdness
            if abs(distance_to_carrot_pose) < snap_distance:
                errors = self.motion_control.get_linear_motion(speed, robot_pose, desired_pose, reverse)
                self.motion_control.linear_pid.unlock_pid()
                linear_speed = errors.x
                horizonal_speed = errors.y
                is_following_carrot = False
            else:
                errors = self.motion_control.get_linear_motion(speed, robot_pose, carrot_pose, reverse)
                self.motion_control.linear_pid.lock_pid(speed)
                linear_speed = errors.x
                horizonal_speed = errors.y
                is_following_carrot = True

            #exit condition
            rel_vec = CartesianVector(robot_pose.x - desired_pose.x, robot_pose.y - desired_pose.y).rotate(-carrot_pose.angle_to(desired_pose))
            
            if rel_vec.x + self.linear_early_exit_range >= 0 and not is_following_carrot:
                break
            
            #angular clamp
            if abs(distance_to_desired_pose) < self.angular_clamp_distance and not is_following_carrot:
                horizonal_speed = self.motion_control.clamp(self.max_clamped_speed, horizonal_speed)

            self.drive_wrapper.spin_left_v(linear_speed - horizonal_speed)
            self.drive_wrapper.spin_right_v(linear_speed + horizonal_speed)
            vex.wait(10, vex.MSEC)
        
        if not in_motion_chain:
            self.drive_wrapper.stop_left()
            self.drive_wrapper.stop_right()
        
    def follow(self, path: Path, kv: float, k: float, timeout: float =None, reverse: bool =False):
        self.motion_control.reset_pid()
        timeout_timer = vex.Timer()
        if timeout != None:
            autoTimeout = timeout
        else:
            autoTimeout = path.length()/self.drive_rate_per_second * 2 * 1000
    
        previous_speed = 0
        while True:
            robot_pose = self.localization.pose
            while True:
                if path.get_current().distance_to(robot_pose) >= path.get_next().distance_to(robot_pose):
                    path.move_to_next_point()
                    if path.done():
                        break
                else:
                    break
            
            if path.done():
                break
        
            
            #update once 1dmp is implemented
            current_speed = (self.drive_wrapper.get_left_velocity() + self.drive_wrapper.get_right_velocity()) / 2
            motion_vector = self.motion_control.get_stanley_motion(path.get_speed(), current_speed, robot_pose, path.get_curvature(), path.get_current(), path.current_distance, path.length(), reverse, kv, k, path.tval)
            # print("linear speed: " + str(motion_vector.x) + "| horizontal speed: " + str(motion_vector.y))
            left_speed = motion_vector.x - motion_vector.y
            right_speed = motion_vector.x + motion_vector.y


            previous_speed = motion_vector.x
            self.drive_wrapper.spin_left_v(left_speed)
            self.drive_wrapper.spin_right_v(right_speed)

            #may need to change for multiple cubics


            vex.wait(10, vex.MSEC)
        
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def drive_until_dist(self, distance, speed, timeout=float("inf")):
        time_timer = vex.Timer()
        self.drive_wrapper.spin_left_v(speed)
        self.drive_wrapper.spin_right_v(speed)
        while time_timer.time(vex.MSEC) < timeout:
            distance_sensor_0.update()
            if distance_sensor_0.distance <= distance and speed > 0:
                break
            if distance_sensor_0.distance >= distance and speed < 0:
                break
        self.drive_wrapper.stop_left()
        self.drive_wrapper.stop_right()
    
    def clear_park_zone(self):
        #macro to clear park zone
        self.drive_until_dist(8, 30, 1000)          
        vex.wait(1000, vex.MSEC)
        self.drive_for_time(-20, 150)
        self.drive_until_dist(3.5, 40, 1000)
        self.drive_for_time(-30, 250)
        self.drive_for_time(30, 150)
        for i in range(3):
            self.arc_for_time(-30, 50, 200)
            self.arc_for_time(50, -30, 200)
    
    def clear_other_park_zone(self):
        self.drive_until_dist(10, 45, 800)
        self.turn_to_heading(0, 100, 100, None)
        self.clear_park_zone()
    
    def exit_park_zone(self):
        self.drive_for_time(-50, 600)
        while self.localization.imu.roll() > 5.5:
            print("rollin!!!")
            self.drive_for_time(-50, 10, False)
            vex.wait(10)
        self.drive_until_dist(23, -25, 1000)
        
        
        

    #FOR PHYSICS PROJECT
    
    def drive_at_percent(self, percent):
        self.drive_wrapper.spin_left_v(percent)
        self.drive_wrapper.spin_right_v(percent)

    def get_avg_torque(self):
        return (self.drive_wrapper.get_left_torque() + self.drive_wrapper.get_right_torque()) / 2
    
    def shake(self, times):
        for _ in range(times):
            self.arc_for_time(30, -30, 100)
            self.arc_for_time(-30, 30, 100)

            

            


            


            
            


        
        
        
        

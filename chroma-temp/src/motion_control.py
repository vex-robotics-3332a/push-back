from helpers import CartesianVector, angle_difference, normalize_to_360
import math
import vex


class PID:
    def __init__(self, Kp, Ki, Kd, slew=float("inf")):
        #I never use Ki so good luck with that (and anti-windup idfk what that does)
        self.kp = Kp
        self.ki = Ki
        self.kd = Kd
        self.slew = slew
        self.min_power = 0
        
        self.previous_error = 0
        self.previous_integral = 0
        self.previous_power = 0
        self.delta_time = 10 

        self.is_locked = False
        self.locked_power = 0

    def reset(self):
        self.previous_error = 0
        self.previous_integral = 0
        self.previous_power = 0
        self.output_power = self.previous_power
        self.is_locked = False
        self.locked_power = 0
        self.min_power = 0
    
    def set_inital_output_power(self, output_power):
        self.output_power = output_power
        self.previous_power = output_power
    
    def set_min_power(self, min_power):
        self.min_power = min_power
    
    def get_power(self, error, scaler=1):
        #My coach did advise me to add a scaler to PID of current speed/100 (so changes remain as a consistent percentage)
        #but I've never found it necessary 

        #Locked value (i.e for motion chain)
        if self.locked_power: return self.locked_power

        proportional = error * self.kp
        integral = (self.previous_integral + error) * self.ki
        derivative = (error - self.previous_error) * self.kd
        output_power = (proportional + integral + derivative) * scaler

        if abs(output_power) < self.min_power and output_power != 0:
            output_power = self.min_power * output_power/abs(output_power)

        power_change = output_power - self.previous_power
        if abs(power_change) > self.slew:
            # print("Slew limit hit")
            if power_change > 0:
                output_power = self.previous_power + self.slew
            else:
                output_power = self.previous_power - self.slew

        self.previous_power = output_power
        self.previous_integral = integral/self.ki if self.ki != 0 else integral
        self.previous_error = error
        self.output_power = output_power
        return self.output_power
    
    def lock_pid(self, power):
        #Locks the PID at a certain power output. Useful for motion chain.
        self.is_locked = True
        self.locked_power = power
    
    def unlock_pid(self):
        self.is_locked = False
        self.locked_power = 0
    
class MotionEvent:
    def __init__(self, callback, start_pose):
        self.callback = callback
        self.start_pose = start_pose
        self.has_run = False
    
    def start(self):
        motion_event_thread = vex.Thread(self.callback)
    
    def crossed(self, robot_pose, path_starting_pose):
        rel_vec = CartesianVector(robot_pose.x - self.start_pose.x, robot_pose.y - self.start_pose.y)
        path_angle = path_starting_pose.angle_to(self.start_pose)
        rel_vec = rel_vec.rotate(-path_angle)
        if rel_vec.x >= 0:
            return True
        return False
    
    def run(self, robot_pose, path_starting_pose):
        if self.crossed(robot_pose, path_starting_pose) and not self.has_run:
            self.start()
            self.has_run = True
    
    def force_run(self):
        self.start()

class MotionControl:
    def __init__(self, localization, linear_pid=None, horizontal_pid=None, angular_pid=None, pure_pursuit_pid=None):
        #localization object is required to get pose
        self.localization = localization
        self.linear_pid = linear_pid
        self.horizontal_pid = horizontal_pid
        self.angular_pid = angular_pid
        self.pure_pursuit_pid = pure_pursuit_pid
        self.MAX_MV = 12700
    
    @staticmethod
    def desaturate(left_power, right_power):
        max_power = max(abs(left_power), abs(right_power))
        if max_power > 12700:
            scale = 12700 / max_power
            left_power *= scale
            right_power *= scale
        return left_power, right_power
    
    def clamp(self, max_speed, speed):
        if abs(speed) > max_speed:
            speed = max_speed * speed/abs(speed)
        return speed
    
    def reset_pid(self):
        if self.linear_pid:
            self.linear_pid.reset()
        if self.horizontal_pid:
            self.horizontal_pid.reset()
        if self.angular_pid:
            self.angular_pid.reset()
    
    def get_angular_power(self, max_speed, current_angle, desired_angle):
        error = angle_difference(current_angle, desired_angle)
        angular_speed = self.angular_pid.get_power(error)
        if abs(angular_speed) > max_speed:
            angular_speed = max_speed * angular_speed/abs(angular_speed)
        return angular_speed

    def get_vec_motion(self, max_speed, current_pose, desired_pose):
        global_error_vec = CartesianVector(desired_pose.x - current_pose.x, desired_pose.y - current_pose.y)
        global_error_vec = global_error_vec.rotate(-current_pose.heading)
        linear_error = global_error_vec.x
        horizontal_error = global_error_vec.y
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.horizontal_pid.get_power(horizontal_error)
        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)
        return CartesianVector(linear_vel, horizontal_vel) 
    
    def get_linear_motion(self, max_speed, current_pose, desired_pose, reverse):
        desired_heading = current_pose.angle_to(desired_pose)
        if reverse:
            # Reverse orientation: face 180° opposite to the target bearing
            horizontal_error = angle_difference(current_pose.heading, desired_heading + 180)
        else:
            horizontal_error = angle_difference(current_pose.heading, desired_heading)

        linear_error = current_pose.signed_distance_to(desired_pose) * math.cos(math.radians(horizontal_error))
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.angular_pid.get_power(horizontal_error)

        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)

        return CartesianVector(linear_vel, horizontal_vel)
    
    def get_pure_pursuit_motion(self, robot_pose, lookahead_pose, dynamic_lookahead, max_speed, current_distance, total_distance, reverse):
        #find curvature in pure pursuit:
        #11.5 is currently a placeholder for the track width
        rel_vec = CartesianVector(lookahead_pose.x - robot_pose.x, lookahead_pose.y - robot_pose.y)
        rel_vec = rel_vec.rotate(-(robot_pose.heading + (180 if reverse else 0)))
        try:
            curvature = (2 * rel_vec.y) / (rel_vec.magnitude()**2)
        except ZeroDivisionError:
            curvature = 0
        
        linear_error = abs((total_distance + dynamic_lookahead) - current_distance) * (-1 if reverse else 1)
        linear_vel = self.linear_pid.get_power(linear_error)
        curvature_limit = max_speed/(abs(curvature) * 11.5/2 + 1)

        if abs(linear_vel) > curvature_limit: 
            linear_vel = curvature_limit * linear_vel/abs(linear_vel)

        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)

        horizontal_feedforward = curvature * linear_vel * 11.5/2 * (-1 if reverse else 1)
        
        horizontal_error = angle_difference(robot_pose.heading, robot_pose.angle_to(lookahead_pose) + (180 if reverse else 0))
        horizontal_pid = self.pure_pursuit_pid.get_power(horizontal_error)
        # print(str(round(horizontal_feedforward, 2)) + ", " + str(round(horizontal_pid, 2)))
        horizontal_vel = horizontal_feedforward + horizontal_pid
        left_power = linear_vel - horizontal_vel
        right_power = linear_vel + horizontal_vel
        left_power, right_power = self.desaturate(left_power, right_power)
        
        return left_power, right_power

        
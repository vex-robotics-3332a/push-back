from helpers import CartesianVector, angle_difference, convert_to_360
import math

class PID:
    def __init__(self, Kp, Ki, Kd, slew=float("inf")):
        #I never use Ki so good luck with that (and anti-windup idfk what that does)
        self.kp = Kp
        self.ki = Ki
        self.kd = Kd
        self.slew = slew
        
        self.previous_error = 0
        self.previous_integral = 0
        self.previous_power = 0
        self.delta_time = 10

    def reset(self):
        self.previous_error = 0
        self.previous_integral = 0
        self.previous_power = 0
    
    def get_change(self, error, scaler=1):
        #scaler should be percentage speed/100 if this is used for 
        

        proportional = error * self.kp
        integral = (self.previous_integral + self.delta_time * error) * self.ki
        derivative = ((error - self.previous_error) / self.delta_time) * self.kd
        output_power = (proportional + integral + derivative) * scaler

        power_change = output_power - self.previous_power
        if abs(power_change) > self.slew:
            print("Slew limit hit")
            if power_change > 0:
                output_power = self.previous_power + self.slew
            else:
                output_power = self.previous_power - self.slew

        self.previous_power = output_power
        self.previous_integral = integral
        self.previous_error = error
        return output_power


class MotionControl:
    def __init__(self, localization, linear_pid=None, horizontal_pid=None, angular_pid=None):
        #localization object is required to get pose
        self.localization = localization
        self.linear_pid = linear_pid
        self.horizontal_pid = horizontal_pid
        self.angular_pid = angular_pid

    def _get_global_error_vec(self, starting_pose, desired_pose):
        return CartesianVector(desired_pose.x - starting_pose.x, desired_pose.y - starting_pose.y)
    
    def get_signed_distance(self, starting_pose, desired_pose):
        distance = math.sqrt((desired_pose.x - starting_pose.x)**2 + (desired_pose.y - starting_pose.y)**2)

        line_angle = math.degrees(math.atan2(desired_pose.y - starting_pose.y, desired_pose.x - starting_pose.x))
        heading_error = angle_difference(starting_pose.heading, line_angle)
        if abs(heading_error) > 90:
            distance *= -1
        
        return distance
    
    def get_local_error(self, starting_pose, desired_pose):
        global_error = self._get_global_error_vec(starting_pose, desired_pose)
        return global_error.rotate(-starting_pose.heading)

    def reset_pid(self):
        self.linear_pid.reset()
        self.horizontal_pid.reset()
        self.angular_pid.reset()
    
    def get_linear_motion_vector(self, max_speed, current_speed, current_pose, desired_pose):
        errors = self.get_local_error(current_pose, desired_pose)
        error_scaler = current_speed/max_speed
        horizontal_change = self.horizontal_pid.get_change(errors.y, error_scaler)
        linear_speed = self.linear_pid.get_change(errors.x)
        if linear_speed > max_speed:
            linear_speed = max_speed
        return CartesianVector(linear_speed, horizontal_change)
    
    def get_angular_power(self, max_speed, current_angle, desired_angle):
        error = desired_angle - current_angle
        angular_speed = self.angular_pid.get_change(error)
        if angular_speed > max_speed:
            angular_speed = max_speed

        return angular_speed
    
    def get_queen_motion(self, max_speed, current_pose, desired_pose):
        linear_error = self.get_signed_distance(current_pose, desired_pose)
        desired_heading = convert_to_360(math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x)))
        delta_heading = angle_difference(desired_heading, current_pose.heading)
        horizontal_error = math.tan(math.radians(delta_heading)) * linear_error * -1
        linear_vel = self.linear_pid.get_change(linear_error)
        horizontal_vel = self.horizontal_pid.get_change(horizontal_error)
        print("linear err: " + str(linear_error))
        if linear_vel > max_speed:
            linear_vel = max_speed

        return CartesianVector(linear_vel, horizontal_vel)
        
        

        

        
    
    
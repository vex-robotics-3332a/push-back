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
    
    def get_power(self, error, scaler=1):
        #scaler should be percentage speed/100 if this is used for 
        

        proportional = error * self.kp
        integral = (self.previous_integral + error) * self.ki
        derivative = (error - self.previous_error) * self.kd
        output_power = (proportional + integral + derivative) * scaler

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
        return output_power
    


class MotionControl:
    def __init__(self, localization, linear_pid=None, horizontal_pid=None, angular_pid=None):
        #localization object is required to get pose
        self.localization = localization
        self.linear_pid = linear_pid
        self.horizontal_pid = horizontal_pid
        self.angular_pid = angular_pid
        
        self.MAX_MV = 12700
    
    def desaturate(left_power, right_power):
        if left_power > 12700:
            left_power * 12700/left_power
            right_power * 12700/left_power
        elif right_power > 12700:
            left_power * 12700/right_power
            right_power * 12700/right_power
        
        return left_power, right_power


    
    def get_signed_distance(self, starting_pose, desired_pose):
        distance = math.sqrt((desired_pose.x - starting_pose.x)**2 + (desired_pose.y - starting_pose.y)**2)

        line_angle = convert_to_360(math.degrees(math.atan2(desired_pose.y - starting_pose.y, desired_pose.x - starting_pose.x)))

        heading_error = angle_difference(starting_pose.heading, line_angle)
        if abs(heading_error) > 90:
            distance *= -1
        
        return distance
    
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
        delta_heading = convert_to_360(math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x))) - current_pose.heading
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.horizontal_pid.get_power(horizontal_error)
        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)
        return CartesianVector(linear_vel, horizontal_vel) 
    
    def get_linear_motion(self, max_speed, current_pose, desired_pose, reverse):
        desired_heading = convert_to_360(math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x)))
        if reverse:
            # Reverse orientation: face 180° opposite to the target bearing
            delta_heading = angle_difference(current_pose.heading, desired_heading + 180)
        else:
            delta_heading = angle_difference(current_pose.heading, desired_heading)

        linear_error = self.get_signed_distance(current_pose, desired_pose) * math.cos(math.radians(delta_heading))
        horizontal_error = delta_heading
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.angular_pid.get_power(horizontal_error)

        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)

        return CartesianVector(linear_vel, horizontal_vel)
    
    def get_arced_motion(self, max_speed, current_pose, desired_pose, reverse):
        desired_heading = convert_to_360(math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x)))
        if reverse:
            # Reverse orientation: face 180° opposite to the target bearing
            delta_heading = angle_difference(current_pose.heading, desired_heading + 180)
        else:
            delta_heading = angle_difference(current_pose.heading, desired_heading)

        linear_error = self.get_signed_distance(current_pose, desired_pose) * (1 - (abs(delta_heading)/90))
        horizontal_error = delta_heading
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.angular_pid.get_power(horizontal_error)

        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)

        return CartesianVector(linear_vel, horizontal_vel)

        
        
        

        

        
    
    
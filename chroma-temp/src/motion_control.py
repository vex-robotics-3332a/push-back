from helpers import CartesianVector, angle_difference, normalize_to_360
import math
import vex


class PID:
    def __init__(self, Kp, Ki, Kd, slew=float("inf"), min_power=0):
        #I never use Ki so good luck with that (and anti-windup idfk what that does)
        self.kp = Kp
        self.ki = Ki
        self.kd = Kd
        self.slew = slew
        self.min_power = min_power
        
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
    
    def set_inital_output_power(self, output_power):
        self.output_power = output_power
        self.previous_power = output_power
    
    def get_power(self, error, scaler=1):
        #My coach did advise me to add a scaler to PID of current speed/100 (so changes remain as a consistent percentage)
        #but I've never found it necessary 

        #Locked value (i.e for motion chain)
        if self.locked_power: return self.locked_power

        proportional = error * self.kp
        integral = (self.previous_integral + error) * self.ki
        derivative = (error - self.previous_error) * self.kd
        output_power = (proportional + integral + derivative) * scaler

        if abs(output_power) < self.min_power:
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
    
    def get_arced_motion(self, max_speed, current_pose, desired_pose, reverse):
        desired_heading = normalize_to_360(math.degrees(math.atan2(desired_pose.y - current_pose.y, desired_pose.x - current_pose.x)))
        if reverse:
            # Reverse orientation: face 180° opposite to the target bearing
            delta_heading = angle_difference(current_pose.heading, desired_heading + 180)
        else:
            delta_heading = angle_difference(current_pose.heading, desired_heading)

        linear_error = current_pose.signed_distance_to(desired_pose) * (1 - (abs(delta_heading)/90))
        horizontal_error = delta_heading
        linear_vel = self.linear_pid.get_power(linear_error)
        horizontal_vel = self.angular_pid.get_power(horizontal_error)

        if abs(linear_vel) > max_speed:
            linear_vel = max_speed * linear_vel/abs(linear_vel)

        return CartesianVector(linear_vel, horizontal_vel)
    
    def get_stanley_motion(self, max_speed, current_speed, current_pose, curvature, path_pose, current_distance, max_distance, reverse, kv, k, tval):
        #So far only doing sideways
        #max_speed is temporary until 1dmp is implemented
        rel_vec = CartesianVector(path_pose.x - current_pose.x, path_pose.y - current_pose.y)
        rel_vec = rel_vec.rotate(-path_pose.heading)

        heading_to_path = math.degrees(math.atan2(rel_vec.y, current_speed/kv))
        heading_error = current_pose.heading_to(path_pose) + heading_to_path

        print("c/kv: " + str(current_speed/kv))
        print("rel_vec.y: " + str(rel_vec.y))
        print("(" + str(current_pose.x) + ", " + str(current_pose.y) + ")" + "ang: " + str(heading_error + current_pose.heading))

        if reverse:
            heading_error += 180
        
        horizontal_error = self.angular_pid.get_power(heading_error)
        linear_error = max_distance - current_distance
        linear_vel = self.linear_pid.get_power(linear_error)
        
        # Scale speed based on curvature to prevent saturation/tipping
        # Formula: v_new = v_old / (1 + k * |curvature|)
        # This prevents the negative speed bug found in subtraction methods


        # Cap speed based on curvature instead of scaling
        # This prevents "sluggishness" by allowing full acceleration until the safe cornering speed is reached.
        # Logic: max_speed / (1 + curvature * k) approximates the kinematic limit for differential drive.
        speed_limit = max_speed / (1 + curvature * k)
        
        if abs(linear_vel) > speed_limit:
            linear_vel = speed_limit * (1 if linear_vel > 0 else -1)
        

        # print("curve speed limit: " + str(speed_limit))
        # print("linear vel: " + str(linear_vel))
        return CartesianVector(linear_vel, horizontal_error)
    
    def clamp(self, max_clamped_speed, speed):
        return max_clamped_speed * speed/abs(speed) if abs(speed) > max_clamped_speed else speed

        
        
        

        

        
    
    
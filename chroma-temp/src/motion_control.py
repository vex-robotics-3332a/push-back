from helpers import CartesianVector

class PID:
    def __init__(self, Kp, Ki, Kd, slew):
        #I never use Ki so good luck with that (and anti-windup idfk what that does)
        self.kp = Kp
        self.ki = Ki
        self.kd = Kd
        self.slew = slew
        
        self.previous_error = 0
        self.previous_integral = 0
        self.previous_power = 0
        self.delta_time = 10
    
    def output(self, error, scaler=1):
        #scaler should be percentage speed/100 if this is used for 
        proportional = error
        integral = self.previous_integral + self.delta_time * error
        derivative = (error - self.previous_error) / self.delta_time
        output_power = (proportional * self.kp + integral * self.ki + derivative * self.kd) * scaler

        power_change = output_power - self.previous_power
        if abs(power_change) > self.slew:
            if power_change > 0:
                output_power = self.previous_power + self.slew
            else:
                output_power = self.previous_power - self.slew

        self.previous_power = output_power
        self.previous_integral = integral
        self.previous_error = error
        return output_power


class MotionControl:
    def __init__(self, localization, linear_pid=None, horizontal_pid=None):
        #localization object is required to get pose
        self.localization = localization
        self.linear_pid = linear_pid
        self.horizontal_pid = horizontal_pid

    def get_global_error_vec(self, starting_pose, desired_pose):
        return CartesianVector(desired_pose.x - starting_pose.x, desired_pose.y - starting_pose.y)
    
    def get_local_error(self, starting_pose, desired_pose):
        global_error = self.get_global_error_vec(starting_pose, desired_pose)
        return global_error.rotate(starting_pose.heading)
    
    
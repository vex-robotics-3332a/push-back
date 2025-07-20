from helpers import CartesianVector

class MotionControl:
    def __init__(self, localization, linear_pid, horizontal_pid):
        #localization object is required to get pose
        self.localization = localization
        self.linear_pid = linear_pid
        self.horizontal_pid = horizontal_pid

    def get_global_error_vec(self, starting_pose, desired_pose):
        return CartesianVector(desired_pose.x - starting_pose.x, desired_pose.y - starting_pose.y)
    
    def get_local_error(self, starting_pose, desired_pose):
        global_error = self.get_global_error_vec(starting_pose, desired_pose)
        return global_error.rotate(starting_pose.heading)
    
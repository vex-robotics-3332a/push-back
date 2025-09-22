class Imu:
    def __init__(self, inertial):
        self.inertial = inertial

    def heading(self):
        return 360 - self.inertial.heading()

    def installed(self):
        return self.inertial.installed()
    
    def set_heading(self, theta):
        self.inertial.set_heading(360 - theta)

    def set_rotation(self, theta):
        self.inertial.set_rotation(theta)
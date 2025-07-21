#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from localization import Pose

class Particle:
    def __init__(self, pose):
        self.pose = pose
        self.weight = 0 
    
    def get_weight_error(self, distance_measurement):
        #Assumes the robot's pose is the particle's pose, then calculates the error if the distance measurement originated from that
        pass
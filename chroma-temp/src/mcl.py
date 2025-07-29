#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from localization import Pose
from helpers import CartesianVector, Pose
from constants import Field
import math
import random

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 1

PARTICLE_AMOUNT = 100
XY_NOISE = 1
XY_NOISE = 1

def gaussian(x):
    return GAUSSIAN_FACTOR * math.exp(-0.5 * (x / GAUSSIAN_STDEV) ** 2) / (GAUSSIAN_STDEV * math.sqrt(2 * math.pi))

class Lidar:
    def __init__(self, sensor, x_off, y_off, angle_offset):
        self.x_off = x_off
        self.y_off = y_off
        self.angle_offset = angle_offset

        self.global_x_off = x_off
        self.global_y_off = y_off
        self.sensor = sensor
        self.distance = 0

    def update(self):
        self.distance = self.sensor.object_distance() 
    
    def update_pose_offset(self, robot_pose):
        robot_heading = robot_pose.heading

        sensor_vector = CartesianVector(self.x_off, self.y_off)
        sensor_vector = sensor_vector.rotate(robot_heading)

        self.global_x_off = sensor_vector.x
        self.global_y_off = sensor_vector.y 

    def get_expected_point(self, robot_pose):
        global_heading = robot_pose.heading + robot_pose.heading
        x_component = self.distance * math.sin(math.radians(global_heading))
        y_component = self.distance * math.cos(math.radians(global_heading))
        return Pose(x_component, y_component, global_heading)
    


class Particle:
    max_error = 3
    def __init__(self, pose: Pose = Pose(0, 0, 0)):
        self.pose = pose
        self.weight = 1/PARTICLE_AMOUNT
    
    def get_distance_error(self, expected_beam_pose):
        #Assumes the robot's pose is the particle's pose, then calculates the error if the distance measurement originated from that
        return min([
            abs(expected_beam_pose.x),
            abs(expected_beam_pose.x - Field.WIDTH),
            abs(expected_beam_pose.y), 
            abs(expected_beam_pose.y - Field.WIDTH)
        ])
        
    def update_delta_noise(self, pose_gain):
        self.pose.set(
            pose_gain.x + XY_NOISE * 2 * (random.random() - 0.5),
            pose_gain.y + XY_NOISE * 2 * (random.random() - 0.5))
    
    def update_weight(self, expected_beam_poses):
        for beam_pose in expected_beam_poses:
            self.weight *= gaussian(self.get_distance_error(beam_pose)) 
    
    def copy(self):
        particle_copy = Particle(self.pose)
        particle_copy.weight = self.weight
        return particle_copy

class MCL:
    def __init__(self):
        self.particles = [Particle() for _ in range(PARTICLE_AMOUNT)]
        self.average_pose = Pose(0, 0, 0)

    def update_particles(self, pose_gain):
        for particle in self.particles:
            particle.update_delta_noise(pose_gain)

    def _get_cumu_weight_list(self, weights):
        cumu_weight_list = []
        current_sum = 0
        for weight in weights:
            current_sum += weight
            cumu_weight_list.append(current_sum)
        return cumu_weight_list

    def _get_sample_offset(self, weights):
        #Treat the resampling process as a spinner with the same amount of arms as particles. Then spin it once.
        random_slice_offset = random.random() / PARTICLE_AMOUNT
        #random slice to offset by ~1 low weight particle worth of slice space
        weight_sum = sum(weights)
        return [(random_slice_offset + i / PARTICLE_AMOUNT) * weight_sum for i in range(PARTICLE_AMOUNT)]
    
    def resample(self):
        weights = [particle.weights for particle in self.particles]
        line_offsets = self._get_sample_offset(weights)
        cumu_weights = self._get_cumu_weight_list(weights)

        new_particles = []

        for line_offset in line_offsets:
            for particle, cumu_weight in zip(self.particles, cumu_weights):
                #If we encounter a particle that's in the "slice" then we duplicate it
                if cumu_weight > line_offset:
                    new_particles.append(particle)
                    break
        
        self.particles = new_particles     
    
    
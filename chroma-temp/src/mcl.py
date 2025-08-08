#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from helpers import CartesianVector, Pose
from constants import Field
import math
import random

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 5  # Increased to make weights less harsh
XY_NOISE = 1
PARTICLE_AMOUNT = 500
MAX_ERROR = 3

def gaussian(x):
    return GAUSSIAN_FACTOR * math.exp(-0.5 * (x / GAUSSIAN_STDEV) ** 2) / (GAUSSIAN_STDEV * math.sqrt(2 * math.pi))

class DistanceSensor:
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
        global_heading = robot_pose.heading + self.angle_offset
        x_component = self.distance * math.sin(math.radians(global_heading))
        y_component = self.distance * math.cos(math.radians(global_heading))
        return Pose(x_component, y_component, global_heading)
    
class Lidar:
    def __init__(self, distance_sensors: list[DistanceSensor]) -> None:
        self.distance_sensors = distance_sensors
    
    def update_sensors(self, robot_pose):
        for sensor in self.distance_sensors:
            sensor.update_pose_offset(robot_pose)
    
    def get_expected_beam_poses(self, robot_pose):
        expected_beam_poses = []
        for sensor in self.distance_sensors:
            expected_beam_poses.append(sensor.get_expected_point(robot_pose))
        return expected_beam_poses
        

class Particle:
    max_error = 3
    def __init__(self, pose: Pose = Pose(0, 0, 0)):
        self.pose = pose
        self.weight = 1/PARTICLE_AMOUNT
    
    def get_distance_error(self, expected_beam_pose):
        actual_distance = math.sqrt(expected_beam_pose.x**2 + expected_beam_pose.y**2)
        sensor_heading = expected_beam_pose.heading
        
        # Predict distance to wall from this particle's position in the sensor direction
        particle_x, particle_y = self.pose.x, self.pose.y
        heading_rad = math.radians(sensor_heading)
        
        distances = []
        
        # Distance to boundaries in sensor direction
        if math.cos(heading_rad) > 0:  # Pointing towards positive x
            dist_to_right = (Field.WIDTH.value - particle_x) / math.cos(heading_rad)
            if dist_to_right > 0:
                distances.append(dist_to_right)
        
        if math.cos(heading_rad) < 0:  # Pointing towards negative x
            dist_to_left = -particle_x / math.cos(heading_rad)
            if dist_to_left > 0:
                distances.append(dist_to_left)
        
        if math.sin(heading_rad) > 0:  # Pointing towards positive y
            dist_to_top = (Field.HEIGHT.value - particle_y) / math.sin(heading_rad)
            if dist_to_top > 0:
                distances.append(dist_to_top)
        
        if math.sin(heading_rad) < 0:  # Pointing towards negative y
            dist_to_bottom = -particle_y / math.sin(heading_rad)
            if dist_to_bottom > 0:
                distances.append(dist_to_bottom)
        
        predicted_distance = min(distances) if distances else float('inf')
        
        # Return the absolute difference between predicted and actual sensor readings
        return abs(predicted_distance - actual_distance)
        
    def update_delta_noise(self, pose_gain):
        updated_pose = Pose(
            pose_gain.x + XY_NOISE * 2 * (random.random() - 0.5),
            pose_gain.y + XY_NOISE * 2 * (random.random() - 0.5),
            pose_gain.heading)
        self.pose += updated_pose
    
    def update_weight(self, expected_beam_poses):
        # Reset weight to base value before updating
        self.weight = 1.0
        for beam_pose in expected_beam_poses:
            self.weight *= gaussian(self.get_distance_error(beam_pose)) 
    
    def copy(self):
        # Create a deep copy with a new pose object
        particle_copy = Particle(Pose(self.pose.x, self.pose.y, self.pose.heading))
        particle_copy.weight = self.weight
        return particle_copy

class MCL:
    def __init__(self, lidar, starting_pose):
        # Initialize particles at starting pose with some initial spread
        self.particles = []
        for _ in range(PARTICLE_AMOUNT):
            # Add random noise to starting position
            noisy_x = starting_pose.x + XY_NOISE * 10 * (random.random() - 0.5)  # Larger initial spread
            noisy_y = starting_pose.y + XY_NOISE * 10 * (random.random() - 0.5)
            self.particles.append(Particle(Pose(noisy_x, noisy_y, starting_pose.heading)))
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)  # Create a copy
        self.lidar = lidar
    
    def update_particles(self, pose_gain):
        expected_beam_poses = self.lidar.get_expected_beam_poses(self.average_pose)
        
        for particle in self.particles:
            particle.update_delta_noise(pose_gain)
            particle.update_weight(expected_beam_poses)

    def _get_cumu_weight_list(self, weights):
        cumu_weight_list = []
        current_sum = 0
        for weight in weights:
            current_sum += weight
            cumu_weight_list.append(current_sum)
        return cumu_weight_list

    def _get_sample_offset(self, weights):
        #Treat the resampling process as a spinner wit  h the same amount of arms as particles. Then spin it once.
        random_slice_offset = random.random() / PARTICLE_AMOUNT
        #random slice to offset by ~1 low weight particle worth of slice space
        weight_sum = sum(weights)
        return [(random_slice_offset + i / PARTICLE_AMOUNT) * weight_sum for i in range(PARTICLE_AMOUNT)]
    
    def resample(self):
        weights = [particle.weight for particle in self.particles]
        line_offsets = self._get_sample_offset(weights)
        cumu_weights = self._get_cumu_weight_list(weights)

        new_particles = []
        x_average = 0
        y_average = 0
        index = 0

        for line_offset in line_offsets:
            while cumu_weights[index] < line_offset:
                index += 1
            chosen_particle = self.particles[index]
            new_particles.append(chosen_particle.copy())
            x_average += chosen_particle.pose.x
            y_average += chosen_particle.pose.y
        
        self.particles = new_particles     
        x_average /= PARTICLE_AMOUNT
        y_average /= PARTICLE_AMOUNT
        self.average_pose = Pose(x_average, y_average, self.average_pose.heading)
        
        
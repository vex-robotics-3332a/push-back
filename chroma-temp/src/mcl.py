#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from helpers import CartesianVector, Pose
from constants import Field
import math
import random

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 5  # Increased to make weights less harsh
XY_NOISE = 1
PARTICLE_AMOUNT = 300
MAX_ERROR = 3

def gaussian(x):
    return GAUSSIAN_FACTOR * math.exp(-0.5 * (x / GAUSSIAN_STDEV) ** 2) / (GAUSSIAN_STDEV * math.sqrt(2 * math.pi))

class DistanceSensor:
    def __init__(self, sensor, pose_offset):
        self.pose_offset = pose_offset
        self.global_pose_offset = pose_offset
        self.sensor = sensor
        self.distance = 0

    def update(self):
        self.distance = self.sensor.object_distance() 
    
    def update_pose_offset(self, particle_heading):
        sensor_vector = CartesianVector(self.pose_offset.x, self.pose_offset.y)
        sensor_vector = sensor_vector.rotate(particle_heading)

        # Offset of sensor in the global frame
        # Since theta isn't varied, we can just add the offset to each particle
        # instead of running the same calculation for each particle
        self.global_pose_offset = Pose(
            sensor_vector.x, 
            sensor_vector.y, 
            self.pose_offset.heading
        )
    
class Lidar:
    def __init__(self, distance_sensors: list[DistanceSensor]) -> None:
        self.distance_sensors = distance_sensors
    
    def update_sensor_offsets(self, robot_pose):
        for sensor in self.distance_sensors:
            sensor.update_pose_offset(robot_pose.heading)
    
    def get_distances(self):
        return [sensor.distance for sensor in self.distance_sensors]
    
    def get_sensor_poses(self, particle_pose):
        return [sensor.global_pose_offset + particle_pose for sensor in self.distance_sensors]

    def get_sensor_pose_offsets(self, particle_pose):
        return [sensor.global_pose_offset for sensor in self.distance_sensors]
    
        

class Particle:
    max_error = 3
    def __init__(self, pose: Pose = Pose(0, 0, 0)):
        self.pose = pose
        self.weight = 1/PARTICLE_AMOUNT
    
    def get_distance_error(self, sin, cos, sensor_pose_offset, distance):
        x, y = sensor_pose_offset.x + self.pose.x, sensor_pose_offset.y + self.pose.y

        try:
            x_dist = abs((Field.WIDTH.value - x)/cos if cos > 0 else x/cos)
        except ZeroDivisionError:
            x_dist = Field.WIDTH.value - x
        try:
            y_dist = abs((Field.HEIGHT.value - y)/sin if sin > 0 else y/sin)
        except ZeroDivisionError:
            y_dist = Field.HEIGHT.value - y

        return abs(min(x_dist, y_dist) - distance)
        
    def update_delta_noise(self, pose_gain):
        updated_pose = Pose(
            pose_gain.x + XY_NOISE * 2 * (random.random() - 0.5),
            pose_gain.y + XY_NOISE * 2 * (random.random() - 0.5),
            pose_gain.heading)
        self.pose += updated_pose
    
    def update_weight(self, sensor_pose_info):
        # Reset weight to base value before updating
        self.weight = 1.0
        for sin, cos, sensor_pose_offset, distance in sensor_pose_info:
            self.weight *= gaussian(self.get_distance_error(sin, cos, sensor_pose_offset, distance)) 
    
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
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)
        self.lidar = lidar
    
    def update_particles(self, pose_gain):
        distances = self.lidar.get_distances()
        sensor_pose_offsets = self.lidar.get_sensor_pose_offsets(self.average_pose)
        sensor_pose_info = []
        for sensor_pose_offset, distance in zip(sensor_pose_offsets, distances):
            #since ALL particles share the same heading, we precalculate all the trigonometry
            sin = math.sin(math.radians(sensor_pose_offset.heading + self.average_pose.heading))
            cos = math.cos(math.radians(sensor_pose_offset.heading + self.average_pose.heading))
            sensor_pose_info.append((sin, cos, sensor_pose_offset, distance))

        for particle in self.particles:
            particle.update_delta_noise(pose_gain)
            # Calculate sensor poses for this specific particle
            particle.update_weight(sensor_pose_info)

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
        self.average_pose = Pose(x_average, y_average, self.particles[0].pose.heading)
        
        
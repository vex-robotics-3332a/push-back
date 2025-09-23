from helpers import CartesianVector, Pose
from constants import field
import math
import random

from vex import INCHES

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 6  # lower -> stricter weighting
XY_NOISE = 0.3
PARTICLE_AMOUNT = 100

MAX_ERROR = 6
INVALID_DISTANCE = 0
MIN_VALID_DISTANCE = 2  # inches
MAX_VALID_DISTANCE = 90 # inches; beyond max sensor range

def gaussian(x):
    return GAUSSIAN_FACTOR * math.exp(-0.5 * (x / GAUSSIAN_STDEV) ** 2) / (GAUSSIAN_STDEV * math.sqrt(2 * math.pi))

class DistanceSensor:
    def __init__(self, sensor, pose_offset):
        self.pose_offset = pose_offset
        self.global_pose_offset = pose_offset
        self.sensor = sensor
        self.distance = 0

    def update(self):
        self.distance = self.sensor.object_distance(INCHES) 
    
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

    def get_sensor_pose_offsets(self):
        return [sensor.global_pose_offset for sensor in self.distance_sensors]
    
    def update(self):
        for sensor in self.distance_sensors:
            sensor.update()

class MCL:
    def __init__(self, lidar, starting_pose):
        self.lidar = lidar
        self.particles = [(starting_pose.x, starting_pose.y) for _ in range(PARTICLE_AMOUNT)]
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)

    def update_delta(self, delta_pose):
        for index in range(PARTICLE_AMOUNT):
            particle = self.particles[index]
            x = particle[0] + delta_pose.x + XY_NOISE * 2 * (random.random() - 0.5)
            y = particle[1] + delta_pose.y + XY_NOISE * 2 * (random.random() - 0.5)
            self.particles[index] = (x, y)

    

    def precompute_sensor_poses(self):
        self.lidar.update_sensor_offsets(self.average_pose)
        sensor_sin = []
        sensor_cos = []
        sensor_pose_offsets = self.lidar.get_sensor_pose_offsets()
        sensor_distances = self.lidar.get_distances()
        for sensor_pose_offset in sensor_pose_offsets:
            sensor_sin.append(math.sin(math.radians(sensor_pose_offset.heading + self.average_pose.heading)))
            sensor_cos.append(math.cos(math.radians(sensor_pose_offset.heading + self.average_pose.heading)))
        return sensor_sin, sensor_cos, sensor_pose_offsets, sensor_distances

    def get_weight(self, particle, sensor_info):
        weight = 1
        for sensor_sin, sensor_cos, sensor_pose_offset, distance in zip(sensor_info[0], sensor_info[1], sensor_info[2], sensor_info[3]):
            sin_sign = 1 - 2 * (sensor_sin < 0)
            cos_sign = 1 - 2 * (sensor_cos < 0)
            sensor_x, sensor_y, = sensor_pose_offset.x + particle[0], sensor_pose_offset.y + particle[1]

            FIELD_WIDTH = field.WIDTH
            FIELD_HEIGHT = field.HEIGHT

            if sensor_cos != 0:
                x_dist = abs(FIELD_WIDTH - sensor_x)/sensor_cos if cos_sign == 1 else sensor_x/sensor_cos
            else:
                x_dist = FIELD_WIDTH - sensor_x

            if sensor_sin != 0:
                y_dist = abs(FIELD_HEIGHT - sensor_y)/sensor_sin if sin_sign == 1 else sensor_y/sensor_sin
            else:
                y_dist = FIELD_HEIGHT - sensor_y

            error = abs(min(x_dist, y_dist) - distance)
            if error > MAX_ERROR:
                weight *= 0.001
            else:
                weight *= gaussian(error)
        return weight
    
    def _get_sample_offset(self, weights):
        #Treat the resampling process as a spinner with the same amount of arms as particles. Then spin it once.
        random_slice_offset = random.random() / PARTICLE_AMOUNT
        #random slice to offset by ~1 low weight particle worth of slice space
        weight_sum = sum(weights)
        return [(random_slice_offset + i / PARTICLE_AMOUNT) * weight_sum for i in range(PARTICLE_AMOUNT)]

    def update(self, pose_gain, heading):
        self.update_delta(pose_gain)
        weights = []
        total_weight = 0

        sensor_info = self.precompute_sensor_poses()
        
        for particle in self.particles:
            weight = self.get_weight(particle, sensor_info)
            weights.append(weight)
            total_weight += weight

        line_offsets = self._get_sample_offset(weights)
        cumu_weights = weights[0] if weights else 0

        new_particles = []
        x_average = 0
        y_average = 0
        index = 0

        for line_offset in line_offsets:
            while line_offset > cumu_weights and index < len(weights) - 1:
                index += 1
                cumu_weights += weights[index]
            chosen_particle = self.particles[index]
            new_particles.append(chosen_particle)
            x_average += chosen_particle[0]
            y_average += chosen_particle[1]
        self.particles = new_particles     
        x_average /= PARTICLE_AMOUNT
        y_average /= PARTICLE_AMOUNT
        self.average_pose = Pose(x_average, y_average, heading)
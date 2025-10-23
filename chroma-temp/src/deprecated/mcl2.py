from helpers import CartesianVector, Pose
from constants import field
import math
import random
import array as arr

from vex import INCHES

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 10  # lower -> stricter weighting
XY_NOISE = 0.3
PARTICLE_AMOUNT = 75

MAX_ERROR = 100
INVALID_DISTANCE = 0
MIN_VALID_DISTANCE = 2  # inches
MAX_VALID_DISTANCE = 90 # inches; beyond max sensor range

def gaussian(x):
    return GAUSSIAN_FACTOR * math.exp(-0.5 * (x / GAUSSIAN_STDEV) ** 2) / (GAUSSIAN_STDEV * math.sqrt(2 * math.pi))

class Heading:
    def __init__(self, theta: float):
        self.cos = math.cos(math.radians(theta))
        self.sin = math.sin(math.radians(theta))
        self.theta = theta
    
    def update_theta(self, theta):
        self.cos = math.cos(math.radians(theta))
        self.sin = math.sin(math.radians(theta))
        self.theta = theta

class DistanceSensor:
    def __init__(self, sensor, pose_offset):
        self.pose_offset = pose_offset
        self.relative_pose = pose_offset
        self.sensor = sensor
        self.distance = 0
        self.heading = Heading(pose_offset.heading)

    def update(self, theta, robot_sin, robot_cos):
        # pass theta in as IMU heading
        self.distance = self.sensor.object_distance(INCHES)
        # Include the sensor's own mounting offset in heading
        self.heading.update_theta(theta + self.pose_offset.heading)

        sensor_vector = CartesianVector(self.pose_offset.x, self.pose_offset.y)
        sensor_vector = sensor_vector.light_rotate(robot_sin, robot_cos)
        self.relative_pose = Pose(sensor_vector.x, sensor_vector.y, self.pose_offset.heading)
        
# Back-compat alias used by simulator mocks
class Sensor(DistanceSensor):
    pass
    
class SensorManager:
    def __init__(self, sensors, imu) -> None:
        self.sensors = sensors
        self.imu = imu
        self.theta = 0
    
    def update(self):
        # Read IMU once per update
        self.theta = self.imu.heading()
        robot_sin = math.sin(math.radians(self.theta))
        robot_cos = math.cos(math.radians(self.theta))
        for sensor in self.sensors:
            sensor.update(self.theta, robot_sin, robot_cos)

class MCL:
    def __init__(self, sensor_manager, starting_pose):
        self.sensor_manager = sensor_manager
        self.particles = [(starting_pose.x, starting_pose.y) for _ in range(PARTICLE_AMOUNT)]
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)

    def update_delta(self, delta_pose):
        for index in range(PARTICLE_AMOUNT):
            particle = self.particles[index]
            x = particle[0] + delta_pose.x + XY_NOISE * 2 * (random.random() - 0.5)
            y = particle[1] + delta_pose.y + XY_NOISE * 2 * (random.random() - 0.5)
            self.particles[index] = (x, y)

    def get_weight(self, particle):
        weight = 1.0
        for sensor in self.sensor_manager.sensors:
            # Gate invalid readings
            # if (
            #     sensor.distance == INVALID_DISTANCE
            #     or sensor.distance < MIN_VALID_DISTANCE
            #     or sensor.distance > MAX_VALID_DISTANCE
            # ):
            #     continue

            FIELD_WIDTH = field.WIDTH
            FIELD_HEIGHT = field.HEIGHT
            x, y = particle[0] + sensor.relative_pose.x, particle[1] + sensor.relative_pose.y

            if sensor.heading.cos != 0:
                x_dist = abs((FIELD_WIDTH - x)/sensor.heading.cos if sensor.heading.cos > 0 else x/sensor.heading.cos)
            else:
                x_dist = FIELD_WIDTH - x

            if sensor.heading.sin != 0:
                y_dist = abs((FIELD_HEIGHT - y)/sensor.heading.sin if sensor.heading.sin > 0 else y/sensor.heading.sin)
            else:
                y_dist = FIELD_HEIGHT - y

            error = abs(min(x_dist, y_dist) - sensor.distance)
            if error > MAX_ERROR:
                weight *= 0.001
            else:
                weight *= gaussian(error)
            
        # print("weight: ", weight)
            
        return weight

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
    
    def update_starting_pose(self, new_pose):
        self.particles = [(new_pose.x + XY_NOISE * 2 * (random.random() - 0.5), new_pose.y + XY_NOISE * 2 * (random.random() - 0.5)) for _ in range(PARTICLE_AMOUNT)]
        self.average_pose = Pose(new_pose.x, new_pose.y, new_pose.heading)

    def update(self, pose_gain):
        self.update_delta(pose_gain)
        self.sensor_manager.update()
        weights = []
        total_weight = 0
        
        for particle in self.particles:
            weight = self.get_weight(particle)
            weights.append(weight)
            total_weight += weight

        line_offsets = self._get_sample_offset(weights)
        cumu_weights = self._get_cumu_weight_list(weights)

        new_particles = []
        x_average = 0
        y_average = 0
        index = 0

        for line_offset in line_offsets:
            while line_offset > cumu_weights[index]:
                index += 1
            chosen_particle = self.particles[index]
            new_particles.append(chosen_particle)
            x_average += chosen_particle[0]
            y_average += chosen_particle[1]
        self.particles = new_particles     
        x_average /= PARTICLE_AMOUNT
        y_average /= PARTICLE_AMOUNT
        self.average_pose = Pose(x_average, y_average, self.sensor_manager.theta)


        #FOR HEATMAP
        return weights
    
    def get_average_pose(self):
        return self.average_pose
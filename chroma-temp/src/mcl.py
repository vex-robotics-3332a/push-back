#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from helpers import CartesianVector, Pose
from constants import field
import math
import random
import vex

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 20  # Tighter likelihood for faster convergence
XY_NOISE = 0.3
PARTICLE_AMOUNT = 500

MAX_ERROR = 60
INVALID_DISTANCE = 0
MIN_VALID_DISTANCE = 2  # inches
MAX_VALID_DISTANCE = 90  # inches (sensor realistic max; below field size)

# Precompute Gaussian constants to avoid repeated work in hot loop
GAUSSIAN_K = 1.0 / (2.0 * GAUSSIAN_STDEV * GAUSSIAN_STDEV)
GAUSSIAN_NORM = GAUSSIAN_FACTOR / (GAUSSIAN_STDEV * math.sqrt(2.0 * math.pi))

def gaussian(x):
    # Retained for compatibility; hot loop uses GAUSSIAN_NORM/GAUSSIAN_K directly
    return GAUSSIAN_NORM * math.exp(-GAUSSIAN_K * x * x)

class DistanceSensor:
    def __init__(self, sensor, pose_offset):
        self.pose_offset = pose_offset
        self.global_pose_offset = pose_offset
        self.sensor = sensor
        self.distance = 0

    def update(self):
        self.distance = self.sensor.object_distance(vex.INCHES) 
    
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
    
    def update_thread(self):
        while True:
            for sensor in self.distance_sensors:
                sensor.update()
            # Yield to avoid CPU starvation
            vex.wait(10, vex.MSEC)
        
#changing to a flattened particle structure:
#(x, y, weight)

def get_distance_error(particle, sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance):
    # Compute sensor global position once
    x = off_x + particle[0]
    y = off_y + particle[1]

    # Local bindings for speed
    WIDTH = field.WIDTH
    HEIGHT = field.HEIGHT
    INF = 1e18
    eps = 1e-6

    # Distance to vertical boundaries along ray using reciprocals when available
    if cos > eps:
        tx = (WIDTH - x) * (inv_cos if inv_cos is not None else 1.0 / cos)
    elif cos < -eps:
        tx = (0.0 - x) * (inv_cos if inv_cos is not None else 1.0 / cos)
    else:
        tx = INF

    # Distance to horizontal boundaries along ray using reciprocals when available
    if sin > eps:
        ty = (HEIGHT - y) * (inv_sin if inv_sin is not None else 1.0 / sin)
    elif sin < -eps:
        ty = (0.0 - y) * (inv_sin if inv_sin is not None else 1.0 / sin)
    else:
        ty = INF

    # Only consider forward intersections
    if tx <= 0.0:
        tx = INF
    if ty <= 0.0:
        ty = INF

    # Choose nearest boundary intersection
    predicted_distance = tx if tx < ty else ty

    # Absolute error to actual sensor reading (branchy abs)
    err = predicted_distance - actual_distance
    return -err if err < 0.0 else err
    
def update_delta_noise(particle, pose_gain):
    dx = pose_gain.x + XY_NOISE * 2 * (random.random() - 0.5)
    dy = pose_gain.y + XY_NOISE * 2 * (random.random() - 0.5)
    return (particle[0] + dx, particle[1] + dy, particle[2])

def update_weight(particle, sensor_pose_info):
    # Reset weight to base value before updating
    w = 1.0
    for sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance in sensor_pose_info:
        if actual_distance == INVALID_DISTANCE:
            continue
        error = get_distance_error(particle, sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance)
        if error > MAX_ERROR:
            w *= 0.001
        else:
            w *= gaussian(error)
    return (particle[0], particle[1], w)

class MCL:
    def __init__(self, lidar: Lidar, starting_pose: Pose):
        # Initialize lidar and particles at starting pose
        self.lidar = lidar
        self.particles = []
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)
        self.update_starting_pose(starting_pose)
        self.benchmark_timer = vex.Timer()

        self.ess = 0
    
    def update_particles(self, pose_gain, imu_heading):
        # start_time = self.benchmark_timer.time(vex.MSEC)
        
        # Update sensor mounting offsets based on current IMU heading
        self.lidar.update_sensor_offsets(Pose(0, 0, imu_heading))
        distances = self.lidar.get_distances()
        sensor_pose_offsets = self.lidar.get_sensor_pose_offsets()
        sensor_pose_info = []
        
        #precomputations for speed
        eps = 1e-6
        for sensor_pose_offset, actual_distance in zip(sensor_pose_offsets, distances):
            #since ALL particles share the same heading, we precalculate all the trigonometry
            sin = math.sin(math.radians(sensor_pose_offset.heading + imu_heading))
            cos = math.cos(math.radians(sensor_pose_offset.heading + imu_heading))
            inv_sin = (1.0 / sin) if abs(sin) > eps else None
            inv_cos = (1.0 / cos) if abs(cos) > eps else None
            # Filter clearly invalid/out-of-range sensor readings
            if (
                actual_distance is None or
                actual_distance <= MIN_VALID_DISTANCE or
                actual_distance >= MAX_VALID_DISTANCE
            ):
                filtered_distance = INVALID_DISTANCE
            else:
                filtered_distance = actual_distance
            sensor_pose_info.append((sin, cos, inv_sin, inv_cos, sensor_pose_offset.x, sensor_pose_offset.y, filtered_distance))
        
        # Compute ESS with unnormalized weights in a numerically stable way
        sum_weights = 0.0
        sum_weights_squared = 0.0
        
        for index, particle in enumerate(self.particles):
            particle = update_delta_noise(particle, pose_gain)
            # Calculate sensor poses for this specific particle
            particle = update_weight(particle, sensor_pose_info)
            w = particle[2]
            self.particles[index] = particle
            sum_weights += w
            sum_weights_squared += w * w

        self.ess = (sum_weights * sum_weights) / sum_weights_squared if sum_weights_squared > 0.0 else 0.0
        # end_time = self.benchmark_timer.time(vex.MSEC)
        # print('time: ' + str(end_time - start_time))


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
    
    def resample(self, imu_heading):
        threshold = 0.5 * PARTICLE_AMOUNT
        weights = [particle[2] for particle in self.particles]
        weight_sum = sum(weights)

        # If particle set is healthy, just compute weighted average pose
        if self.ess > threshold or weight_sum == 0:
            if weight_sum > 0:
                x_average = 0.0
                y_average = 0.0
                for particle, w in zip(self.particles, weights):
                    x_average += particle[0] * w
                    y_average += particle[1] * w
                x_average /= weight_sum
                y_average /= weight_sum
            else:
                # Fallback to equal-weight average if all weights are zero
                x_average = sum(p[0] for p in self.particles) / PARTICLE_AMOUNT
                y_average = sum(p[1] for p in self.particles) / PARTICLE_AMOUNT
            self.average_pose = Pose(x_average, y_average, imu_heading)
            return

        # Otherwise, perform systematic resampling
        random_slice_offset = random.random() / PARTICLE_AMOUNT
        cumu_weights = self._get_cumu_weight_list(weights)


        new_particles = []
        x_average = 0.0
        y_average = 0.0
        index = 0

        # start_time = self.benchmark_timer.time(vex.MSEC)
        for n in range(PARTICLE_AMOUNT):
            line_offset = (random_slice_offset + n / PARTICLE_AMOUNT) * weight_sum
            while cumu_weights[index] < line_offset and index < PARTICLE_AMOUNT - 1:
                index += 1
            chosen_particle = self.particles[index]
            clone = (chosen_particle[0], chosen_particle[1], 1.0 / PARTICLE_AMOUNT)
            new_particles.append(clone)
            x_average += chosen_particle[0]
            y_average += chosen_particle[1]
        # end_time = self.benchmark_timer.time(vex.MSEC)
        self.particles = new_particles

        x_average /= PARTICLE_AMOUNT
        y_average /= PARTICLE_AMOUNT
        self.average_pose = Pose(x_average, y_average, imu_heading)
    
    def get_average_pose(self):
        return self.average_pose
    
    def update_starting_pose(self, new_pose):
        # Reset particle cloud around the provided starting pose
        new_particles = []
        for _ in range(PARTICLE_AMOUNT):
            # Add random noise to starting position
            noisy_x = new_pose.x + XY_NOISE * 10 * (random.random() - 0.5)  # Larger initial spread
            noisy_y = new_pose.y + XY_NOISE * 10 * (random.random() - 0.5)
            new_particles.append((noisy_x, noisy_y, 1.0 / PARTICLE_AMOUNT))
        self.particles = new_particles
        self.average_pose = Pose(new_pose.x, new_pose.y, new_pose.heading)
        
        
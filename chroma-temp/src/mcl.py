#THIS IS A PSUEDOCODE, PLEASE DO NOT INCLUDE IN MAIN
from helpers import CartesianVector, Pose
from constants import field
import math
import random
import vex

GAUSSIAN_FACTOR = 1
GAUSSIAN_STDEV = 20  # Increased to make weights less harsh
XY_NOISE = 1
PARTICLE_AMOUNT = 400

MAX_ERROR = 6
INVALID_DISTANCE = 0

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
        
        

class Particle:
    def __init__(self, xy):
        # Store as a plain (x, y) tuple for lower overhead
        self.pose = (xy[0], xy[1])
        self.weight = 1/PARTICLE_AMOUNT
    
    def get_distance_error(self, sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance):
        # Compute sensor global position once
        x = off_x + self.pose[0]
        y = off_y + self.pose[1]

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
        
    def update_delta_noise(self, pose_gain):
        dx = pose_gain.x + XY_NOISE * 2 * (random.random() - 0.5)
        dy = pose_gain.y + XY_NOISE * 2 * (random.random() - 0.5)
        self.pose = (self.pose[0] + dx, self.pose[1] + dy)
    
    def update_weight(self, sensor_pose_info):
        # Reset weight to base value before updating
        self.weight = 1.0
        for sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance in sensor_pose_info:
            if actual_distance == INVALID_DISTANCE:
                continue
            error = self.get_distance_error(sin, cos, inv_sin, inv_cos, off_x, off_y, actual_distance)
            if error > MAX_ERROR:
                self.weight *= 0.001
            else:
                self.weight *= gaussian(error)
    
    def copy(self):
        particle_copy = Particle((self.pose[0], self.pose[1]))
        particle_copy.weight = self.weight
        return particle_copy

class MCL:
    def __init__(self, lidar: Lidar, starting_pose: Pose):
        # Initialize lidar and particles at starting pose
        self.lidar = lidar
        self.particles = []
        self.average_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)
        self.update_starting_pose(starting_pose)
        self.benchmark_timer = vex.Timer()
    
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
            sensor_pose_info.append((sin, cos, inv_sin, inv_cos, sensor_pose_offset.x, sensor_pose_offset.y, actual_distance))
        
        
        
        for particle in self.particles:
            particle.update_delta_noise(pose_gain)
            # Calculate sensor poses for this specific particle
            particle.update_weight(sensor_pose_info)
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
        weights = [particle.weight for particle in self.particles]

        weight_sum = sum(weights)
        random_slice_offset = random.random() / PARTICLE_AMOUNT

        start_time = self.benchmark_timer.time(vex.MSEC)
        cumu_weights = self._get_cumu_weight_list(weights)
        end_time = self.benchmark_timer.time(vex.MSEC)

        new_particles = []
        x_average = 0
        y_average = 0
        index = 0

        
        for n in range(PARTICLE_AMOUNT):
            line_offset = (random_slice_offset + n / PARTICLE_AMOUNT) * weight_sum
            while cumu_weights[index] < line_offset:
                index += 1
            chosen_particle = self.particles[index]
            new_particles.append(chosen_particle.copy())
            x_average += chosen_particle.pose[0]
            y_average += chosen_particle.pose[1]
        
        print('time: ' + str(end_time - start_time))
        self.particles = new_particles     
        x_average /= PARTICLE_AMOUNT
        y_average /= PARTICLE_AMOUNT
        self.average_pose = Pose(x_average, y_average, imu_heading)
    
    def get_average_pose(self):
        return self.average_pose
    
    def update_starting_pose(self, new_pose):
        # Reset particle cloud around the provided starting pose
        self.particles = []
        for _ in range(PARTICLE_AMOUNT):
            # Add random noise to starting position
            noisy_x = new_pose.x + XY_NOISE * 10 * (random.random() - 0.5)  # Larger initial spread
            noisy_y = new_pose.y + XY_NOISE * 10 * (random.random() - 0.5)
            self.particles.append(Particle((noisy_x, noisy_y)))
        self.average_pose = Pose(new_pose.x, new_pose.y, new_pose.heading)
        
        
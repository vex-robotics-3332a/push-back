from mcl import MCL, Lidar
from robot_sim.mock_localization import MockLocalization, MockDistance
from helpers import Pose
import math
import time

def mock_lidar():
    return Lidar([MockDistance(Pose(0, 0, 0)).create_distance_sensor(), MockDistance(Pose(0, 0, 90)).create_distance_sensor(), MockDistance(Pose(0, 0, 180)).create_distance_sensor(), MockDistance(Pose(0, 0, 270)).create_distance_sensor()])

class MCLBenchmark:
    def __init__(self):
        self.mcl = MCL(mock_lidar(), Pose(0, 0, 0))
        self.particle_amount = len(self.mcl.particles)

        self.particle_update_time = 0

        self.weight_update_times = []
        self.particle_delta_noise_times = []
        self.sensor_poses_times = []

        self.sample_offset_times = []
        self.cumu_weight_list_times = []
        self.stochastic_resample_times = []


    def benchmark_single_iteration(self):
        self.mcl.update_particles(Pose(0, 1, 0))
        self.mcl.resample()

    def time_particle_update(self, pose_gain):
        particle_update_start_time = time.time()
        distances = self.mcl.lidar.get_distances()

        sensor_poses_start_time = time.time()
        sensor_pose_offsets = self.mcl.lidar.get_sensor_pose_offsets(self.mcl.average_pose)
        sensor_pose_info = []
        for sensor_pose_offset, distance in zip(sensor_pose_offsets, distances):
            #since ALL particles share the same heading, we precalculate all the trigonometry
            sin = math.sin(math.radians(sensor_pose_offset.heading + self.mcl.average_pose.heading))
            cos = math.cos(math.radians(sensor_pose_offset.heading + self.mcl.average_pose.heading))
            sensor_pose_info.append((sin, cos, sensor_pose_offset, distance))
        sensor_poses_end_time = time.time()

        for particle in self.mcl.particles:

            particle_delta_noise_start_time = time.time()
            particle.update_delta_noise(pose_gain)
            particle_delta_noise_end_time = time.time()

            weight_update_start_time = time.time()
            particle.update_weight(sensor_pose_info)
            weight_update_end_time = time.time()

            self.weight_update_times.append(weight_update_end_time - weight_update_start_time)
            self.particle_delta_noise_times.append(particle_delta_noise_end_time - particle_delta_noise_start_time)
            self.sensor_poses_times.append(sensor_poses_end_time - sensor_poses_start_time)

        particle_update_end_time = time.time()
        self.particle_update_time = particle_update_end_time - particle_update_start_time

    def time_resample(self):
        weights = [particle.weight for particle in self.mcl.particles]
        sample_offset_start_time = time.time()
        line_offsets = self.mcl._get_sample_offset(weights)
        sample_offset_end_time = time.time()
        self.sample_offset_times.append(sample_offset_end_time - sample_offset_start_time)

        cumu_weight_list_start_time = time.time()
        cumu_weights = self.mcl._get_cumu_weight_list(weights)
        cumu_weight_list_end_time = time.time()
        self.cumu_weight_list_times.append(cumu_weight_list_end_time - cumu_weight_list_start_time)

        new_particles = []
        x_average = 0
        y_average = 0
        index = 0

        stochastic_resample_start_time = time.time()
        for line_offset in line_offsets:
            while cumu_weights[index] < line_offset:
                index += 1
            chosen_particle = self.mcl.particles[index]
            new_particles.append(chosen_particle.copy())
            x_average += chosen_particle.pose.x
            y_average += chosen_particle.pose.y
        stochastic_resample_end_time = time.time()
        self.stochastic_resample_times.append(stochastic_resample_end_time - stochastic_resample_start_time)

        self.mcl.particles = new_particles     
        x_average /= self.particle_amount
        y_average /= self.particle_amount
        self.mcl.average_pose = Pose(x_average, y_average, self.mcl.particles[0].pose.heading)

    def log_results(self):
        print("--------------------------------")
        print(f"Particle update time: {self.particle_update_time}")
        print("--------------------------------")
        print(f"Weight update times:")
        print("Average: ", sum(self.weight_update_times) / len(self.weight_update_times))
        print("Total: ", sum(self.weight_update_times))
        print("--------------------------------")
        print(f"Particle delta noise times:")
        print("Average: ", sum(self.particle_delta_noise_times) / len(self.particle_delta_noise_times))
        print("Total: ", sum(self.particle_delta_noise_times))
        print("--------------------------------")
        print(f"Sensor poses times:")
        print("Average: ", sum(self.sensor_poses_times) / len(self.sensor_poses_times))
        print("Total: ", sum(self.sensor_poses_times))
        print("--------------------------------")
        print(f"Sample offset times:")
        print("Average: ", sum(self.sample_offset_times) / len(self.sample_offset_times))
        print("Total: ", sum(self.sample_offset_times))
        print("--------------------------------")
        print(f"Cumulative weight list times:")
        print("Average: ", sum(self.cumu_weight_list_times) / len(self.cumu_weight_list_times))
        print("Total: ", sum(self.cumu_weight_list_times))
        print("--------------------------------")
        print(f"Stochastic resample times:")
        print("Average: ", sum(self.stochastic_resample_times) / len(self.stochastic_resample_times))
        print("Total: ", sum(self.stochastic_resample_times))
        print("--------------------------------")

    def run_benchmark(self):
        self.time_particle_update(Pose(0, 1, 0))
        self.time_resample()
        self.log_results()

if __name__ == "__main__":
    benchmark = MCLBenchmark()
    benchmark.run_benchmark()
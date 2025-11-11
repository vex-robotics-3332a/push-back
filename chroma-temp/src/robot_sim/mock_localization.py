#Define distance sensors individually for mock purposes
import math
import vex 
from constants import field
from deprecated.mcl2 import MCL, SensorManager, DistanceSensor
from helpers import Pose
import random

class MockIMU:
    def __init__(self):
        self.theta = 0
    
    def heading(self):
        return self.theta
    
    def set_heading(self, heading):
        self.theta = heading

class MockDistance:
    def __init__(self, offset):
        self.offset = offset
        self.stub_sensor_instance = vex.Distance(1)
        self.close_range_noise = 0 #raw inches
        self.close_range_max = 8 #inches
        self.long_range_noise_percent = 0 #percent of distance
    
    def get_pose(self, robot_pose):
        sensor_x = robot_pose.x + self.offset.x * math.cos(math.radians(robot_pose.heading)) - self.offset.y * math.sin(math.radians(robot_pose.heading))
        sensor_y = robot_pose.y + self.offset.x * math.sin(math.radians(robot_pose.heading)) + self.offset.y * math.cos(math.radians(robot_pose.heading))
        
        # Calculate sensor's global heading (robot heading + sensor angle offset)
        sensor_heading = robot_pose.heading + self.offset.heading
        return Pose(sensor_x, sensor_y, sensor_heading)

    def _get_noisy_return(self, distance):
        if distance < self.close_range_max:
            return distance + self.close_range_noise * (random.random() - 0.5)
        else:
            return distance + distance * self.long_range_noise_percent * (random.random() - 0.5)

    def _get_distance_to_wall(self, robot_pose):
        """
        Calculate the distance a sensor would measure from its pose to the nearest field boundary.
        
        Args:
            robot_pose: Pose object containing robot's x, y, and heading
            
        Returns:
            float: Distance to nearest field boundary in the sensor's direction
        """
        # Calculate sensor's global position by applying offset to robot pose
        sensor_x = robot_pose.x + self.offset.x * math.cos(math.radians(robot_pose.heading)) - self.offset.y * math.sin(math.radians(robot_pose.heading))
        sensor_y = robot_pose.y + self.offset.x * math.sin(math.radians(robot_pose.heading)) + self.offset.y * math.cos(math.radians(robot_pose.heading))
        
        # Calculate sensor's global heading (robot heading + sensor angle offset)
        sensor_heading = robot_pose.heading + self.offset.heading
        
        # Calculate distances to each field boundary in the sensor's direction
        # Convert heading to radians for trigonometry
        heading_rad = math.radians(sensor_heading)
        
        distances = []
        
        # Distance to right boundary (x = field.WIDTH.value)
        if math.cos(heading_rad) > 0:  # Pointing towards positive x
            dist_to_right = (field.WIDTH - sensor_x) / math.cos(heading_rad)
            if dist_to_right > 0:
                distances.append(dist_to_right)
        
        # Distance to left boundary (x = 0)
        if math.cos(heading_rad) < 0:  # Pointing towards negative x
            dist_to_left = -sensor_x / math.cos(heading_rad)
            if dist_to_left > 0:
                distances.append(dist_to_left)
            
        # Distance to top boundary (y = field.HEIGHT.value)
        if math.sin(heading_rad) > 0:  # Pointing towards positive y
            dist_to_top = (field.HEIGHT - sensor_y) / math.sin(heading_rad)
            if dist_to_top > 0:
                distances.append(dist_to_top)
        
        # Distance to bottom boundary (y = 0)
        if math.sin(heading_rad) < 0:  # Pointing towards negative y
            dist_to_bottom = -sensor_y / math.sin(heading_rad)
            if dist_to_bottom > 0:
                distances.append(dist_to_bottom)
        
        # Return the minimum distance (closest boundary)
        if distances:
            return self._get_noisy_return(min(distances))
        else:
            # If no valid distances (edge case), return a large number
            return float('inf')
    
    def update_stub_sensor(self, robot_pose):
        #updates stub sensor 
        self.stub_sensor_instance.distance = self._get_distance_to_wall(robot_pose)
    
    def create_distance_sensor(self):
        #Create DistanceSensor instance for MCL
        #Returns a DistanceSensor that uses our vex.Distance sensor
        return DistanceSensor(self.stub_sensor_instance, self.offset)

    
    

class MockLocalization:
    def __init__(self, mock_distance_sensors, starting_pose):
        self.mock_sensors = mock_distance_sensors  # List of MockDistance objects
        self.true_pose = Pose(starting_pose.x, starting_pose.y, starting_pose.heading)  # Create a copy
        self.delta_pose = Pose(0, 0, 0)

        # Create DistanceSensor objects for MCL
        self.distance_sensors = [sensor.create_distance_sensor() for sensor in self.mock_sensors]
        
        # Create Lidar object that MCL expects
        self.lidar = SensorManager(self.distance_sensors, MockIMU())

        self.mcl: MCL = MCL(self.lidar, starting_pose)
        self.weights = []
    
    def update_stub_sensors(self, robot_pose):
        """Update all mock sensors with current robot pose"""
        for sensor in self.mock_sensors:
            sensor.update_stub_sensor(robot_pose)

    
    def localization_loop(self, true_pose, previous_pose):
        """Main localization loop - updates sensors, particles, and resamples"""
        # Update sensor readings based on true pose
        self.update_stub_sensors(true_pose)
        
        # Update MCL sensor distances from vex sensors
        for sensor in self.distance_sensors:
            sensor.update(true_pose.heading)
        
        # Update sensor pose offsets based on current average pose
        self.lidar.imu.set_heading(true_pose.heading)
        self.lidar.update(self.mcl.average_pose.heading)
        
        # Calculate pose change since last loop based on TRUE robot movement
        delta_pose = true_pose - previous_pose
        if delta_pose.x != 0 or delta_pose.y != 0:
            print(f"Delta pose: x={delta_pose.x:.2f}, y={delta_pose.y:.2f}, heading={delta_pose.heading:.2f}")
            self.delta_pose = delta_pose

        # Update particles with motion model and sensor data
        #if delta_pose.x != 0 or delta_pose.y != 0:
        self.mcl.update_particles(delta_pose, self.true_pose.heading)
        
        # Resample particles based on weights
        self.mcl.resample(self.true_pose.heading)
    
    def rewrite_localization_loop(self, true_pose, previous_pose):
        """Rewrite localization loop to use new MCL2"""
        robot_sin = math.sin(math.radians(true_pose.heading))
        robot_cos = math.cos(math.radians(true_pose.heading))
        self.lidar.imu.set_heading(true_pose.heading)
        self.lidar.update()
        self.update_stub_sensors(true_pose)
        for sensor in self.distance_sensors:
            sensor.update(true_pose.heading, robot_sin, robot_cos)

        
        delta_pose = true_pose - previous_pose
        self.weights = self.mcl.update(delta_pose)
        
        

            



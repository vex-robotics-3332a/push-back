from helpers import CartesianVector, Pose
from constants import field
import math
from vex import INCHES

class DistanceSensor:
    def __init__(self, sensor, pose_offset):
        self.pose_offset = pose_offset
        self.global_pose_offset = pose_offset
        self.sensor = sensor
        self.distance = 0

    def update(self):
        self.distance = self.sensor.object_distance(INCHES) 
    
    def update_pose_offset(self, heading):
        sensor_vector = CartesianVector(self.pose_offset.x, self.pose_offset.y)
        sensor_vector = sensor_vector.rotate(heading)

        # Offset of sensor in the global frame

        self.global_pose_offset = Pose(
            sensor_vector.x, 
            sensor_vector.y, 
            self.pose_offset.heading
        )

    def get_pose(self, heading, wall_angle, pose):
        self.update()
        if self.distance > field.WIDTH:
            print("Sensor" + str(self.pose_offset.heading) + " - Failed sensor reset" + str(self.distance))
            return Pose(-1, -1, -1)
        self.update_pose_offset(heading)

        sensor_world_heading = heading + self.pose_offset.heading
        heading_against_wall = sensor_world_heading - wall_angle
        perpendicular_distance_to_wall = math.cos(math.radians(heading_against_wall)) * self.distance
        
        if wall_angle == 0:
            # Right wall at x = field.WIDTH
            x = field.WIDTH - perpendicular_distance_to_wall - self.global_pose_offset.x
            return Pose(x, pose.y, pose.heading)
        elif wall_angle == 90:  
            # Top wall at y = field.HEIGHT
            y = field.HEIGHT - perpendicular_distance_to_wall - self.global_pose_offset.y
            return Pose(pose.x, y, pose.heading)
        elif wall_angle == 180:
            # Left wall at x = 0
            x = perpendicular_distance_to_wall - self.global_pose_offset.x
            return Pose(x, pose.y, pose.heading)
        elif wall_angle == 270:
            # Bottom wall at y = 0
            y = perpendicular_distance_to_wall - self.global_pose_offset.y
            return Pose(pose.x, y, pose.heading)
        else:
            raise Exception("Invalid wall angle - " + str(wall_angle))
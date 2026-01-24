from helpers import Pose
import math

class CubicBezierCurve:
    #storing bezier as an actual bezier instead of point list
    def __init__(self, p0: Pose, p1: Pose, p2: Pose, p3: Pose):
        self.p0 = p0
        self.p1 = p1
        self.p2 = p2
        self.p3 = p3

        
        self.length = self.calculate_length(10)
    
    def get_point(self, t: float) -> Pose:
        x = (1 - t)**3 * self.p0.x + 3 * (1 - t)**2 * t * self.p1.x + 3 * (1 - t) * t**2 * self.p2.x + t**3 * self.p3.x
        y = (1 - t)**3 * self.p0.y + 3 * (1 - t)**2 * t * self.p1.y + 3 * (1 - t) * t**2 * self.p2.y + t**3 * self.p3.y
        return Pose(x, y)
    
    def calculate_length(self, resolution: int) -> float:
        length = 0
        prev_point = self.get_point(0)
        for i in range(1, resolution + 1):
            t = i / resolution
            curr_point = self.get_point(t)
            dist = math.sqrt((curr_point.x - prev_point.x)**2 + (curr_point.y - prev_point.y)**2)
            length += dist
            prev_point = curr_point
        return length

class Path:
    def __init__(self, bezier: CubicBezierCurve, point_density: int = 400):
        self.bezier = bezier
        self.point_density = point_density
        self.tval = 1/point_density
        self.current_distance = 0
    
    def get_current(self) -> Pose:
        xy_pose = self.bezier.get_point(self.tval)
        heading = xy_pose.angle_to(self.get_next())
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def get_next(self) -> Pose:
        xy_pose = self.bezier.get_point(self.tval + 1/self.point_density)
        heading = xy_pose.angle_to(self.bezier.get_point(self.tval + 2/self.point_density))
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def move_to_next_point(self):
        self.current_distance += self.get_current().distance_to(self.get_next())
        self.tval += 1/self.point_density
    
    def length(self) -> float:
        return self.bezier.calculate_length(self.point_density)
    
    def done(self) -> bool:
        if self.tval >= 1:
            return True
        return False
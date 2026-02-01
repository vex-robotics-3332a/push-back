from helpers import Pose
import math

class CubicBezierCurve:
    #storing bezier as an actual bezier instead of point list
    def __init__(self, p0: Pose, p1: Pose, p2: Pose, p3: Pose, speed: float):
        self.p0 = p0
        self.p1 = p1
        self.p2 = p2
        self.p3 = p3
        self.speed = speed
        
        self.length = self.calculate_length(10)
    
    def get_point(self, t: float) -> Pose:
        x = (1 - t)**3 * self.p0.x + 3 * (1 - t)**2 * t * self.p1.x + 3 * (1 - t) * t**2 * self.p2.x + t**3 * self.p3.x
        y = (1 - t)**3 * self.p0.y + 3 * (1 - t)**2 * t * self.p1.y + 3 * (1 - t) * t**2 * self.p2.y + t**3 * self.p3.y
        return Pose(x, y)
        
    
    def get_curvature(self, t: float) -> float:
        # First derivative (velocity vector)
        dx = 3 * (1 - t)**2 * (self.p1.x - self.p0.x) + 6 * (1 - t) * t * (self.p2.x - self.p1.x) + 3 * t**2 * (self.p3.x - self.p2.x)
        dy = 3 * (1 - t)**2 * (self.p1.y - self.p0.y) + 6 * (1 - t) * t * (self.p2.y - self.p1.y) + 3 * t**2 * (self.p3.y - self.p2.y)

        # Second derivative (acceleration vector)
        ddx = 6 * (1 - t) * (self.p2.x - 2 * self.p1.x + self.p0.x) + 6 * t * (self.p3.x - 2 * self.p2.x + self.p1.x)
        ddy = 6 * (1 - t) * (self.p2.y - 2 * self.p1.y + self.p0.y) + 6 * t * (self.p3.y - 2 * self.p2.y + self.p1.y)

        # Curvature formula: k = |dx*ddy - dy*ddx| / (dx^2 + dy^2)^(3/2)
        numerator = abs(dx * ddy - dy * ddx)
        denominator = (dx**2 + dy**2)**1.5

        if denominator == 0:
            return 0 # Handle straight line or singular points
        
        return numerator / denominator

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
    def __init__(self, beziers: list[CubicBezierCurve], point_density: int = 400):
        self.beziers = beziers
        self.current_bezier_index = 0
        self.point_density = point_density
        self.tval = 1/point_density
        self.current_distance = 0
    
    def get_current(self) -> Pose:
        xy_pose = self.beziers[self.current_bezier_index].get_point(self.tval)
        heading = xy_pose.angle_to(self.get_next())
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def get_next(self) -> Pose:
        xy_pose = self.beziers[self.current_bezier_index].get_point(self.tval + 1/self.point_density)
        heading = xy_pose.angle_to(self.beziers[self.current_bezier_index].get_point(self.tval + 2/self.point_density))
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def move_to_next_point(self):
        self.current_distance += self.get_current().distance_to(self.get_next())
        self.tval += 1/self.point_density
        if self.tval >= 1:
            print("moving on")
            self.current_bezier_index += 1
            self.tval = 1/self.point_density
    
    def get_angular_change(self) -> float:
        #heading to implements angle_difference
        return self.get_current().heading_to(self.get_next())
        
    def get_curvature(self) -> float:
        return self.beziers[self.current_bezier_index].get_curvature(self.tval)
    
    def length(self) -> float:
        return sum(bezier.length for bezier in self.beziers)
    
    def get_speed(self) -> float:
        return self.beziers[self.current_bezier_index].speed
    

    def done(self) -> bool:
        if self.current_bezier_index >= len(self.beziers):
            return True
        return False
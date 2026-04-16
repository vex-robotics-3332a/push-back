from helpers import CartesianVector, Pose
import math

class CubicBezierCurve:
    #storing bezier as an actual bezier instead of point list
    def __init__(self, p0: Pose, p1: Pose, p2: Pose, p3: Pose, speed: float, resolution: float):
        self.p0 = p0
        self.p1 = p1
        self.p2 = p2
        self.p3 = p3
        self.speed = speed
        self.resolution = resolution if resolution > 0 else 0.1
        #For VEX purposes, each point will be a max of 0.6" away, so 200 will be enough
        self.length = self.calculate_length(200)
        self.point_density = max(self.length / self.resolution, 1)
    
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
    def __init__(self, beziers: list[CubicBezierCurve]):
        self.beziers = beziers
        #if true, sets the first point of each bezier to the current robot pose
        self.current_bezier_index = 0
        #rough distance between each point on the path
        self.current_distance = 0
        self.tval = 0

    def get_current(self) -> Pose:
        current_bezier = self.beziers[self.current_bezier_index]
        xy_pose = current_bezier.get_point(self.tval)
        heading = xy_pose.angle_to(self.get_next())
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def get_next(self) -> Pose:
        current_bezier = self.beziers[self.current_bezier_index]
        xy_pose = current_bezier.get_point(self.tval + 1/current_bezier.point_density)
        heading = xy_pose.angle_to(current_bezier.get_point(self.tval + 2/current_bezier.point_density))
        return Pose(xy_pose.x, xy_pose.y, heading)
    
    def move_to_next_point(self):
        current_bezier = self.beziers[self.current_bezier_index]
        self.current_distance += self.get_current().distance_to(self.get_next())
        self.tval += 1/current_bezier.point_density
        if self.tval >= 1 and self.current_bezier_index < len(self.beziers) - 1:
            print("moving on")
            self.current_bezier_index += 1
            current_bezier = self.beziers[self.current_bezier_index]
            self.tval = 1/current_bezier.point_density
    
    def done(self, robot_pose, early_exit):
        last_bezier = self.beziers[len(self.beziers) - 1]
        last_pose = last_bezier.get_point(1)
        tangent_angle = last_bezier.get_point(1 - 1/last_bezier.point_density).angle_to(last_pose)
        

        #Constructing a relative vector at the end 
        rel_vec = CartesianVector(robot_pose.x - last_pose.x, robot_pose.y - last_pose.y)
        rel_vec = rel_vec.rotate(-tangent_angle)
        return rel_vec.x + early_exit >= 0
    
    def get_closest_point_tval(self, robot_pose) -> float:
        closest_tval = None
        closest_distance = float("inf")
        for bezier in self.beziers:
            for i in range(0, bezier.point_density):
                point = bezier.get_point(i/bezier.point_density)
                distance = robot_pose.distance_to(point)
                if distance < closest_distance:
                    closest_tval = i/bezier.point_density
                    closest_distance = distance
        return closest_tval
        
    def get_curvature(self, tval: float) -> float:
        return self.beziers[self.current_bezier_index].get_curvature(tval)
    
    def length(self) -> float:
        return sum(bezier.length for bezier in self.beziers)
    
    def get_speed(self) -> float:
        return self.beziers[self.current_bezier_index].speed
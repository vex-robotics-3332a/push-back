import math

class CartesianVector:
    def __init__(self, x, y):
        self.x = x
        self.y = y

    def __add__(self, other):
        return CartesianVector(self.x + other.x, self.y + other.y)
    
    def __sub__(self, other):
        return CartesianVector(self.x - other.x, self.y - other.y)
    
    def __mul__(self, other):
        return CartesianVector(self.x * other.x, self.y * other.y)
    
    def __truediv__(self, other):
        return CartesianVector(self.x / other.x, self.y / other.y)
    
    def __repr__(self):
        return "CartesianVector(x=" + str(self.x) + ", y=" + str(self.y) + ")"
    
    def __str__(self):
        return "CartesianVector(x=" + str(round(self.x, 2)) + ", y=" + str(round(self.y, 2)) + ")"
    
    def light_rotate(self, sin, cos):
        return CartesianVector(self.x * cos - self.y * sin, self.x * sin + self.y * cos)

    def rotate(self, theta):
        return CartesianVector(self.x * math.cos(math.radians(theta)) - self.y * math.sin(math.radians(theta)), self.x * math.sin(math.radians(theta)) + self.y * math.cos(math.radians(theta)))
    
    def to_polar(self):
        return PolarVector(math.sqrt(self.x**2 + self.y**2), math.degrees(math.atan2(self.y, self.x)))

class PolarVector:
    def __init__(self, magnitude, theta):
        self.magnitude = magnitude
        self.theta = theta

    def __add__(self, other):
        return PolarVector(self.magnitude + other.magnitude, self.theta + other.theta)
    
    def __sub__(self, other):
        return PolarVector(self.magnitude - other.magnitude, self.theta - other.theta)
    
    def __mul__(self, other):
        return PolarVector(self.magnitude * other.magnitude, self.theta + other.theta)
    
    def __truediv__(self, other):
        return PolarVector(self.magnitude / other.magnitude, self.theta - other.theta)
    
    def __repr__(self):
        return "PolarVector(magnitude=" + str(self.magnitude) + ", theta=" + str(self.theta) + ")"
    
    def __str__(self):
        return "PolarVector(magnitude=" + str(round(self.magnitude, 2)) + ", theta=" + str(round(self.theta, 2)) + ")"
    
    def rotate(self, theta):
        return PolarVector(self.magnitude, self.theta + theta)

    def to_cartesian(self):
        return CartesianVector(self.magnitude * math.cos(math.radians(self.theta)), self.magnitude * math.sin(math.radians(self.theta)))

class Pose:
    def __init__(self, x=0, y=0 , heading=0) -> None:
        self.x = x
        self.y = y
        self.heading = heading

    def __eq__(self, other):
        if not isinstance(other, Pose):
            return False
        return self.x == other.x and self.y == other.y and self.heading == other.heading

    def set(self, x=None, y=None , heading=None) -> None:
        self.x = x if x is not None else self.x
        self.y = y if y is not None else self.y
        self.heading = heading if heading != None else self.heading
    
    def angle_to(self, pose):
        return normalize_to_360(math.degrees(math.atan2(pose.y - self.y, pose.x - self.x)))
    
    def signed_distance_to(self, pose):
        distance = math.sqrt((pose.x - self.x)**2 + (pose.y - self.y)**2)
        line_angle = normalize_to_360(math.degrees(math.atan2(pose.y - self.y, pose.x - self.x)))
        heading_error = angle_difference(self.heading, line_angle)
        if abs(heading_error) > 90:
            distance *= -1
        return distance
    
    def heading_to(self, pose):
        return angle_difference(self.heading, pose.heading)
    
    def distance_to(self, pose):
        return math.sqrt((pose.x - self.x)**2 + (pose.y - self.y)**2)

    def __add__(self, pose):
        return Pose(self.x + pose.x, self.y + pose.y, self.heading + pose.heading)
    
    def __sub__(self, pose):
        return Pose(self.x - pose.x, self.y - pose.y, self.heading - pose.heading)
    
    def __truediv__(self, scalar):
        return Pose(self.x / scalar, self.y / scalar, self.heading)
    
    def __repr__(self):
        return "X: " + str(self.x) + ", Y: " + str(self.y) + ", Heading: " + str(self.heading)

    def get_rounded(self):
        return "X: " + str(round(self.x, 2)) + ", Y: " + str(round(self.y, 2)) + ", Heading: " + str(round(self.heading, 2))

def angle_difference(theta_1, theta_2):
    diff = theta_2 - theta_1
    if diff > 180:
        diff -= 360
    elif diff < -180:
        diff += 360
    return diff

def normalize_to_360(theta):
    return theta % 360 

def convert_to_180(theta):
    return theta % 180


def average_angle(theta_1, theta_2):
    theta_1 = normalize_to_360(theta_1)
    theta_2 = normalize_to_360(theta_2)    
    diff = angle_difference(theta_1, theta_2)
    result = theta_1 + diff / 2
    return normalize_to_360(result)
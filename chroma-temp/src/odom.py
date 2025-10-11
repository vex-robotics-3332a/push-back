import math
from helpers import PolarVector, average_angle, angle_difference



class DriveTracker:
    def __init__(self, motors, gear_ratio):
        #basic drivetrain wrapper to interace with a drivetrain side for odometry purposes
        self.motors = motors
        self.gear_ratio = gear_ratio
    
    def position(self):
        position = 0
        for motor in self.motors:
            position += motor.position()
        return position/len(self.motors) * self.gear_ratio
    
    def reset_position(self):
        for motor in self.motors:
            motor.reset_position()

class NullTracker:
    #Blank tracker to represent no tracking in an axis (i.e no lateral wheel)
    def __init__(self):
        pass
    
    def get_chord_length(self, start_theta, end_theta):
        return 0
    
    def reset(self):
        pass

class TrackingWheel:
    def __init__(self, encoder, wheel_diameter, offset):
        self.encoder = encoder
        self.wheel_diameter = wheel_diameter
        self.previous_travel = 0
        self.offset = offset

    def _get_travel(self):
        return self.encoder.position()/360 * self.wheel_diameter * math.pi
    
    def get_chord_length(self, start_theta, end_theta):
        #Takes the length of the arc, the robot's start theta (or heading) and end theta, returns chord length
        try:
            #Special angle_difference function to grab the smallest angle between two angles
            #i.e 350 and 10 is -20, not 340
            delta_theta = angle_difference(start_theta, end_theta)
            #Accounts for the radius of the arc, and the wheel offset
            arc_radius = (self._get_travel() - self.previous_travel)/math.radians(delta_theta) - self.offset
            #Chord length formula
            chord_length = 2 * arc_radius * math.sin(math.radians(delta_theta) / 2)
        except ZeroDivisionError:
            chord_length = self._get_travel() - self.previous_travel
        finally:
            self.previous_travel = self._get_travel()
            return chord_length
    
    def reset(self):
        self.previous_travel = 0
        self.encoder.reset_position()
    
class TrackingWheels:
    def __init__(self, linear_tracker=NullTracker(), horizontal_tracker=NullTracker()):
        self.linear_tracker = linear_tracker
        self.horizontal_tracker = horizontal_tracker
    
    def reset_encoders(self):
        #I really don't think i need to explain this
        if self.horizontal_tracker:
            self.horizontal_tracker.reset()
        if self.linear_tracker:
            self.linear_tracker.reset()
            
    def _get_local_frame_vectors(self, start_theta, end_theta):
        #Returns two "vectors"

        linear_vector_magnitude = self.linear_tracker.get_chord_length(start_theta, end_theta)
        horizontal_vector_magnitude = self.horizontal_tracker.get_chord_length(start_theta, end_theta)
        local_frame_angle = average_angle(start_theta, end_theta)

        #Horizontal vector has a local theta of 90
        return PolarVector(linear_vector_magnitude, local_frame_angle), PolarVector(horizontal_vector_magnitude, local_frame_angle + 90)

    
    def get_global_frame_gain_vector(self, start_theta, end_theta):
        local_frame_vectors = self._get_local_frame_vectors(start_theta, end_theta)
        linear_vector = local_frame_vectors[0].to_cartesian()
        horizontal_vector = local_frame_vectors[1].to_cartesian()

        #combine vectors
        return linear_vector + horizontal_vector

        



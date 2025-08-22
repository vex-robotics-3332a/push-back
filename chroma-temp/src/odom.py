import math
from helpers import PolarVector, average_angle, angle_difference

class TrackingWheel:
    def __init__(self, encoder, wheel_diameter, offset):
        self.encoder = encoder
        self.wheel_diameter = wheel_diameter
        self.previous_travel = 0
        self.offset = offset

    def _get_travel(self):
        return self.encoder.position()/360 * self.wheel_diameter * math.pi
    
    def get_chord_length(self, start_theta, end_theta):
        try:
            delta_theta = angle_difference(start_theta, end_theta)
            arc_radius = (self._get_travel() - self.previous_travel)/math.radians(delta_theta) - self.offset #accounts for wheel offset
            chord_length = 2 * arc_radius * math.sin(math.radians(delta_theta) / 2)
        except ZeroDivisionError:
            chord_length = self._get_travel() - self.previous_travel
        finally:
            self.previous_travel = self._get_travel()
            return chord_length
    
    def reset(self):
        self.previous_travel = 0
        self.encoder.set_position(0)
    
class Odometry:
    def __init__(self, linear_tracker=None, horizontal_tracker=None):
        self.linear_tracker = linear_tracker
        self.horizontal_tracker = horizontal_tracker
    
    def reset_encoders(self):
        self.linear_tracker.reset()
        self.horizontal_tracker.reset()
            

    def _get_local_frame_vectors(self, start_theta, end_theta):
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

        



import pygame
import math
from constants import field
from helpers import Pose

'''
Before running this file, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src

yes 90% of this is vibecoded I'm never touching pygame ever again
'''

class Render:
    def __init__(self):
        pygame.init()
        self.scale = 5
        self.scaled_width = field.WIDTH * self.scale
        self.scaled_height = field.HEIGHT * self.scale
        self.screen = pygame.display.set_mode((self.scaled_width, self.scaled_height))
        self.clock = pygame.time.Clock()
        
    
    def convert_to_pygame_pose(self, pose):
        #Convert pose to bottom left origin
        return Pose(pose.x * self.scale, (field.HEIGHT - pose.y) * self.scale, -math.radians(pose.heading))
    
    def render_distance_ray(self, sensor_pose, distance, color):
        sensor_heading_radians = math.radians(sensor_pose.heading)
        sin = math.sin(sensor_heading_radians)
        cos = math.cos(sensor_heading_radians)
        expected_hit = Pose(cos * distance + sensor_pose.x, sin * distance + sensor_pose.y, 0)

        converted_sensor_pose = self.convert_to_pygame_pose(sensor_pose)
        converted_expected_hit = self.convert_to_pygame_pose(expected_hit)
        pygame.draw.line(self.screen,
                         color,
                         (converted_sensor_pose.x, converted_sensor_pose.y),
                         (converted_expected_hit.x, converted_expected_hit.y),
                         1)

    def draw_heading_indicator(self, pose, color):
        converted_pose = self.convert_to_pygame_pose(pose)
        pygame.draw.line(self.screen, 
                         color, 
                         (converted_pose.x, converted_pose.y), 
                         (converted_pose.x + 10 * math.cos(converted_pose.heading), converted_pose.y + 10 * math.sin(converted_pose.heading)), 
                         2)

    def render_field(self):
        pygame.draw.rect(self.screen, (255, 255, 255), (0, 0, self.scaled_width, self.scaled_height), 2)

    def render_particle(self, particle_or_pose, color):
        # Supports Pose or flattened (x, y, weight) tuple/list
        if isinstance(particle_or_pose, (tuple, list)):
            x = particle_or_pose[0]
            y = particle_or_pose[1]
            converted_pose = self.convert_to_pygame_pose(Pose(x, y, 0))
            pygame.draw.circle(self.screen, color, (converted_pose.x, converted_pose.y), 4)
            return
        converted_pose = self.convert_to_pygame_pose(particle_or_pose)
        pygame.draw.circle(self.screen, color, (converted_pose.x, converted_pose.y), 4)
        self.draw_heading_indicator(particle_or_pose, color)
    
    def get_heatmap_color(self, particle_weight, average_weight, max_weight, min_weight):
        """
        Generate a color based on particle weight relative to weight range.
        Returns RGB color tuple where:
        - Low weights (minimum) = Nearly black (20, 20, 20)
        - High weights (maximum) = Yellow (255, 255, 0)
        Higher weight particles are yellow and more visible.
        """
        if max_weight == min_weight:
            # All weights are equal, return neutral color
            return (128, 128, 128)
        
        # Normalize weight to 0-1 range
        normalized_weight = (particle_weight - min_weight) / (max_weight - min_weight)
        
        # Create color mapping from nearly black to yellow:
        # 0.0 (lowest weight) -> Nearly black (20, 20, 20)
        # 1.0 (highest weight) -> Yellow (255, 255, 0)
        
        # Interpolate from nearly black to yellow
        black_r, black_g, black_b = 20, 20, 20
        yellow_r, yellow_g, yellow_b = 255, 255, 0
        
        red = int(black_r + (yellow_r - black_r) * normalized_weight)
        green = int(black_g + (yellow_g - black_g) * normalized_weight)
        blue = int(black_b + (yellow_b - black_b) * normalized_weight)
        
        return (red, green, blue)
    
    def render_weighted_particles(self, particles):
        if not particles:
            return
        
        # Calculate weight statistics
        if isinstance(particles[0], (tuple, list)):
            weights = [p[2] for p in particles]
        else:
            weights = [particle.weight for particle in particles]
        average_weight = sum(weights) / len(weights)
        max_weight = max(weights)
        min_weight = min(weights)
        
        # Render each particle with heatmap color
        if isinstance(particles[0], (tuple, list)):
            for x, y, w in particles:
                color = self.get_heatmap_color(w, average_weight, max_weight, min_weight)
                self.render_particle((x, y, w), color)
        else:
            for particle in particles:
                color = self.get_heatmap_color(particle.weight, average_weight, max_weight, min_weight)
                self.render_particle(particle.pose, color)
    
    def render_true_pose(self, robot_pose):
        self.render_particle(robot_pose, (255, 0, 0))
    
    def render_average_pose(self, average_pose):
        self.render_particle(average_pose, (3, 148, 252))

    def clear(self):
        self.screen.fill((0, 0, 0))
    
    def flip(self):
        pygame.display.flip()
    
    def tick(self):
        #simulate 10ms clock speed of vexv5 brain
        self.clock.tick(100)

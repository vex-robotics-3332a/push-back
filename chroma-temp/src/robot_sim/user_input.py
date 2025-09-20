import pygame
from constants import field
from helpers import Pose, CartesianVector, PolarVector
import math

MOVEMENT_SPEED = 0.5

def check_quit_event(events):
    """Check for quit events from a pre-fetched event list"""
    for event in events:
        if event.type == pygame.QUIT:
            return False
    return True

def convert_to_pygame_pose(pose, scale):
    return Pose(pose.x * scale, (field.HEIGHT - pose.y) * scale, -math.radians(pose.heading))

# TODO: 90% of this is vibecoded I'm never touching pygame ever again
def convert_to_robot_pose(pose, scale):
    robot_x = pose.x / scale
    robot_y = field.HEIGHT - (pose.y / scale)
    return Pose(robot_x, robot_y, pose.heading)

def get_movement_vector(true_pose):
    """Get movement vector based on currently pressed keys (continuous input)"""
    keys = pygame.key.get_pressed()
    movement_vector = PolarVector(0, true_pose.heading)
    
    # Handle forward/backward movement
    if keys[pygame.K_w]:
        movement_vector.magnitude += MOVEMENT_SPEED
    if keys[pygame.K_s]:
        movement_vector.magnitude -= MOVEMENT_SPEED
    
    # Handle rotation
    if keys[pygame.K_a]:
        movement_vector.theta += 1
    if keys[pygame.K_d]:
        movement_vector.theta -= 1
    
    return movement_vector

def move_true_pose(true_pose):
    """Move the true pose based on mouse input from a pre-fetched event list"""
    movement_vector = get_movement_vector(true_pose)
    updated_pose = true_pose + Pose(movement_vector.to_cartesian().x, movement_vector.to_cartesian().y, 0)
    updated_pose.heading = movement_vector.theta
    return updated_pose


def kidnap_true_pose(events, scale, true_pose):
    for event in events:
        if event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1:
                # Get mouse position in pygame coordinates
                mouse_x, mouse_y = pygame.mouse.get_pos()
                # Create a temporary pose with pygame coordinates
                pygame_pose = Pose(mouse_x, mouse_y, true_pose.heading)
                # Convert to robot coordinates and return
                return convert_to_robot_pose(pygame_pose, scale)
    return true_pose
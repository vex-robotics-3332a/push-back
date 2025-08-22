import pygame
from constants import Field
from helpers import Pose, CartesianVector, PolarVector
import math

MOVEMENT_SPEED = 1

def check_quit_event(events):
    """Check for quit events from a pre-fetched event list"""
    for event in events:
        if event.type == pygame.QUIT:
            return False
    return True

def convert_to_pygame_pose(pose, scale):
    return Pose(pose.x * scale, (Field.HEIGHT.value - pose.y) * scale, -math.radians(pose.heading))

def convert_to_robot_pose(pose, scale):
    robot_x = pose.x / scale
    robot_y = Field.HEIGHT.value - (pose.y / scale)
    return Pose(robot_x, robot_y, pose.heading)

def get_true_pose_heading(events, scale, true_pose):
    """Get movement vector from mouse clicks using a pre-fetched event list"""
    for event in events:
        if event.type == pygame.MOUSEBUTTONDOWN:
            mouse_pos = pygame.mouse.get_pos()
            mouse_pose = convert_to_robot_pose(Pose(mouse_pos[0], mouse_pos[1], 0), scale)
            mouse_vector = CartesianVector(mouse_pose.x - true_pose.x, mouse_pose.y - true_pose.y)
            return mouse_vector.to_polar()
        
    return PolarVector(0, 0)

def move_true_pose(events, scale, true_pose):
    """Move the true pose based on mouse input from a pre-fetched event list"""
    movement_vector = get_true_pose_heading(events, scale, true_pose)
    true_pose.x += movement_vector.magnitude * MOVEMENT_SPEED * math.cos(math.radians(movement_vector.theta))
    true_pose.y += movement_vector.magnitude * MOVEMENT_SPEED * math.sin(math.radians(movement_vector.theta))
    return true_pose

def move_true_pose_heading(events, scale, true_pose):
    for event in events:
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_LEFT:
                true_pose.heading += 10
            elif event.key == pygame.K_RIGHT:
                true_pose.heading -= 10
    return true_pose
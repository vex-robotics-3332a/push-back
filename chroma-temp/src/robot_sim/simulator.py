import os
import sys

# Ensure project src is on sys.path when running this file directly
current_dir = os.path.dirname(os.path.abspath(__file__))
src_dir = os.path.abspath(os.path.join(current_dir, os.pardir))
if src_dir not in sys.path:
    sys.path.insert(0, src_dir)
    
from render import Render
from mock_localization import MockLocalization, MockDistance
from helpers import Pose
from robot_sim.terminal_log import calculate_weight_diversity, log_info
from robot_sim.user_input import check_quit_event, move_true_pose, kidnap_true_pose
import pygame
import time
'''
This is the main file

Before running this file, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

render = Render()
sensors = [MockDistance(Pose(6.6, -2.7, 0)), MockDistance(Pose(4.25, 5, 90)), MockDistance(Pose(-3.75, -3.125, 180)), MockDistance(Pose(4.25, -5, 270))]
localization = MockLocalization(sensors, Pose(72, 72, 45))

def render_distance_sensor_rays():
    for mock_sensor in localization.mock_sensors:
            sensor_distance = mock_sensor.stub_sensor_instance.distance
            sensor_pose = mock_sensor.get_pose(localization.true_pose)

            render.render_distance_ray(sensor_pose, sensor_distance, (255, 255, 255))

def main():
    render.render_field()
    previous_pose = localization.true_pose
    running = True
    while running:
        #TODO: who knew claude was this bad at writing code
        start_time = time.time()
        render.clear()
        # Get events once per frame and pass to all functions that need them
        events = pygame.event.get()

        localization.true_pose = move_true_pose(localization.true_pose)
        localization.true_pose = kidnap_true_pose(events, render.scale, localization.true_pose)
        running = check_quit_event(events)
        localization.rewrite_localization_loop(localization.true_pose, previous_pose)

        render.render_field()

        # Render particles with heatmap colors based on weights
        render.render_particles_with_heatmap(localization.mcl.particles, localization.weights)

        render.render_true_pose(localization.true_pose)
        render.render_average_pose(localization.mcl.average_pose)

        #TODO: new functioawn, just testing rn
        render_distance_sensor_rays()
        previous_pose = localization.true_pose
            

    
        render.flip()
        render.tick()
        end_time = time.time()
        time_taken = end_time - start_time
        # log_info(localization.mcl.average_pose, localization.true_pose, localization.delta_pose, 0, time_taken)




if __name__ == "__main__":
    main()
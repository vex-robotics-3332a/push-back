from render import Render
from mock_localization import MockLocalization, MockDistance
from helpers import Pose
from robot_sim.terminal_log import calculate_weight_diversity, log_info
from robot_sim.user_input import check_quit_event, move_true_pose, move_true_pose_heading
import pygame
import time
'''
This is the main file

Before running this file, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

render = Render()
sensors = [MockDistance(Pose(0, 0, 0)), MockDistance(Pose(0, 0, 90)), MockDistance(Pose(0, 0, 180)), MockDistance(Pose(0, 0, 270))]
localization = MockLocalization(sensors, Pose(72, 72, 45))



def main():
    render.render_field()
    running = True
    while running:
        #TODO: who knew claude was this bad at writing code
        start_time = time.time()
        render.clear()
        # Get events once per frame and pass to all functions that need them
        events = pygame.event.get()
        localization.true_pose = move_true_pose(events, render.scale, localization.true_pose)
        localization.true_pose = move_true_pose_heading(events, render.scale, localization.true_pose)
        running = check_quit_event(events)

        localization.localization_loop()

        render.render_field()

        # Render particles with heatmap colors based on weights
        render.render_weighted_particles(localization.mcl.particles)
        render.render_true_pose(localization.true_pose)
        render.render_average_pose(localization.mcl.average_pose)

        #TODO: new function, just testing rn
        #Render confirmed to work, put in actual distances
        for mock_sensor in localization.mock_sensors:
            sensor_distance = mock_sensor.stub_sensor_instance.distance
            sensor_pose = mock_sensor.get_pose(localization.true_pose)

            render.render_distance_ray(sensor_pose, sensor_distance, (255, 255, 255))

    
        render.flip()
        render.tick()
        end_time = time.time()
        time_taken = end_time - start_time
        log_info(localization.mcl.average_pose, localization.true_pose, localization.delta_pose, calculate_weight_diversity(localization.mcl.particles), time_taken)




if __name__ == "__main__":
    main()
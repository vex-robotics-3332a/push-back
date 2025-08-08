from render import Render
from mock_localization import MockLocalization, MockDistance
from helpers import Pose
from robot_sim.terminal_log import calculate_weight_diversity, log_info
from robot_sim.user_input import check_quit_event, move_true_pose
import pygame

'''
Before running this file, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
'''

render = Render()
sensors = [MockDistance(Pose(0, 0, 0)), MockDistance(Pose(0, 0, 90)), MockDistance(Pose(0, 0, 180)), MockDistance(Pose(0, 0, 270))] #0 x y offset for now
localization = MockLocalization(sensors, Pose(72, 72, 45))



def main():
    render.render_field()
    running = True
    while running:
        render.clear()
        
        # Get events once per frame and pass to all functions that need them
        events = pygame.event.get()
        running = check_quit_event(events)
        localization.true_pose = move_true_pose(events, render.scale, localization.true_pose)
        localization.localization_loop()

        render.render_field()

        # Render particles with heatmap colors based on weights
        render.render_weighted_particles(localization.mcl.particles)
        render.render_true_pose(localization.true_pose)
        render.render_average_pose(localization.mcl.average_pose)

        log_info(localization.mcl.average_pose, localization.true_pose, localization.delta_pose, calculate_weight_diversity(localization.mcl.particles))
    
        render.flip()
        render.tick()




if __name__ == "__main__":
    main()
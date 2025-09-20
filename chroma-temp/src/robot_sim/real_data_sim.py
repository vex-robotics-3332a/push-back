from render import Render
from mock_localization import MockLocalization, MockDistance
from helpers import Pose
from robot_sim.terminal_log import calculate_weight_diversity, log_info
import json

'''
Takes a txt file with a structure like this:

[
    {sensor_vals: [s1, s2, s3, s4], 
    odom: [x, y], 
    heading: Imu heading},

    {sensor_vals: [s1, s2, s3, s4], 
    odom: [x, y], 
    heading: Imu heading},
]

main list holds each iteration
In each iteration:
- sensor vals contains 4 sensor values, (front, right, back, left)
- odom x, y as a gain
- IMU heading
because of v5 brain clock speed each iteration is every 10ms
'''

'''
This is the main file for real data simulation

Before running this file, run:

export PYTHONPATH=~/code/vex/push-back/chroma-temp/src
''' 

def load_real_data(file_path):
    with open(file_path, 'r') as file:
        return json.load(file)

def main():
    real_data = load_real_data('data.txt')
    

if __name__ == '__main__':
    main()
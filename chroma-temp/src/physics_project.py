#Temporary for the physics project (Finding static & kinetic μ of bot)

import vex
from main import chassis
from motion_control import MotionControl
#We are taking only encoder readings  + some very basic velocity commands (no correction)

def find_static_mu():
    encoder_reading = 0
    current_voltage_percent = 0
    chassis.set_brake_mode(vex.BrakeType.HOLD)
    chassis.drive_wrapper.reset_position()
    while encoder_reading < 1:
        encoder_reading = (chassis.drive_wrapper.get_left_distance_traveled() + chassis.drive_wrapper.get_right_distance_traveled())/2
        current_voltage_percent += 1
        chassis.drive_at_percent(current_voltage_percent)
        print(str(chassis.get_avg_torque()) + ", " + str(encoder_reading))
        vex.wait(10, vex.MSEC)

    torque = chassis.get_avg_torque()
    print("Ending Torque: " + str(torque))
    chassis.stop()


def find_kinetic_mu():
    #drive at percent is actually a raw voltage, as it percentage into a fed voltage out of 12v
    acceleration = 0
    total_accel_ticks = 0
    target = 100
    time = vex.Timer()

    #Raw time to stop the robot for now since it's consistent enough
    while time.time(vex.MSEC) < 1000:
        chassis.motion_control.linear_pid.get_power(target)
        chassis.drive_for_time(target, 1000)
    chassis.stop() #coast from here
    previous_velocity = (chassis.drive_wrapper.get_left_velocity() + chassis.drive_wrapper.get_right_velocity())/2
    while (current_velocity - previous_velocity) >= 0.001:
        current_velocity = chassis.drive_wrapper.get_velocity_SI_units()
        #10ms poll rate
        acceleration += (current_velocity - previous_velocity)/0.01 #m/s^2
        previous_velocity = current_velocity
        total_accel_ticks += 1
        vex.wait(10, vex.MSEC)
    acceleration /= total_accel_ticks
    print("Acceleration: " + str(acceleration))
        




    
#Temporary for the physics project (Finding static & kinetic μ of bot)

import vex
from main import chassis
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
    chassis.drive_at_percent(100)
    #tune this so it hits 100% ()
    vex.wait(5000, vex.MSEC)

    
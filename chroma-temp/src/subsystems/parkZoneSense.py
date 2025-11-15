'''
The park zone sensor is a system that detects when the robot has crossed the park zone and stops the robot.
The park zone is a zone on the field with two raised bumps that the robot has to drive over, meaning
the optical sensor needs to detect two pulses of a different color light in order to determine that the robot h
as stopped.

from chassis, use drive_for_time in a seperate thread (with inf time) and .stop() that thread when the stop condition is met.

make sure that there is a minimum time window (0.5s) between two pulses in order to avoid false positives.

stop the robot when two pulses are detected.

the park zone sensor is an optical sensor. when it detects a pulse, it is either red or blue (so check for Color.RED or Color.BLUE)
'''
import vex

class ParkZoneSense:
    def __init__(self, park_zone_sensor, chassis):
        self.park_zone_sensor = park_zone_sensor
        self.park_zone_sensor.set_light(100)
        self.chassis = chassis
    
    def hue_in_range(self, h, start, end):
        # Supports wrap-around ranges like 50 -> 0
        if start <= end:
            return (h >= start) and (h <= end)
        else:
            return (h >= start) or (h <= end)
    
    def park(self, speed, timeout):
        timer = vex.Timer()
        drive_thread = vex.Thread(lambda: self.chassis.drive_for_time(speed, timeout))
        start_time = timer.time(vex.MSEC)
        while (timer.time(vex.MSEC) - start_time) < timeout:
            hue = self.park_zone_sensor.hue()
            is_red = self.hue_in_range(hue, 0, 20)   # wraps around 360 -> 0
            is_blue = self.hue_in_range(hue, 140, 200)
            if is_red or is_blue:
                drive_thread.stop()
                self.chassis.stop()
                break
        drive_thread.stop()
        self.chassis.stop()

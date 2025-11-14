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
    
    def drive_over_park_zone(self, speed, timeout):
        drive_thread = vex.Thread(lambda: self.chassis.drive_for_time(speed, 10**12))
        timer = vex.Timer()
        start_time_ms = timer.time(vex.MSEC)
        
        pulses_detected = 0
        in_pulse = False
        last_pulse_time_ms = None
        min_separation_ms = 500
        while (timer.time(vex.MSEC) - start_time_ms) < timeout:
            color = self.park_zone_sensor.color()
            is_valid_color = (color == vex.Color.RED) or (color == vex.Color.BLUE)
            print(str(color)+ ", is_valid_color: " + str(is_valid_color))
            
            now_ms = timer.time(vex.MSEC)
            
            if is_valid_color and not in_pulse:
                if last_pulse_time_ms is None or (now_ms - last_pulse_time_ms) >= min_separation_ms:
                    pulses_detected += 1
                    last_pulse_time_ms = now_ms
                    # If we have reached or exceeded two pulses, immediately cut off drive
                    if pulses_detected >= 2:
                        drive_thread.stop()
                        self.chassis.stop()
                        break
                in_pulse = True
            elif not is_valid_color and in_pulse:
                in_pulse = False
            
            # Safety: if pulses somehow exceeds 2, also stop immediately
            if pulses_detected > 2:
                drive_thread.stop()
                self.chassis.stop()
                break
            
            vex.wait(10, vex.MSEC)
        drive_thread.stop()
        self.chassis.stop()
        
        return pulses_detected >= 2

    def drive_over_park_zone_hue(self, speed, timeout):
        def hue_in_range(h, start, end):
            # Supports wrap-around ranges like 50 -> 0
            if start <= end:
                return (h >= start) and (h <= end)
            else:
                return (h >= start) or (h <= end)
        
        drive_thread = vex.Thread(lambda: self.chassis.drive_for_time(speed, 10**12))
        timer = vex.Timer()
        start_time_ms = timer.time(vex.MSEC)
        
        pulses_detected = 0
        in_pulse = False
        last_pulse_time_ms = None
        min_separation_ms = 700
        while (timer.time(vex.MSEC) - start_time_ms) < timeout:
            hue = self.park_zone_sensor.hue()
            is_red = hue_in_range(hue, 40, 10)   # wraps around 360 -> 0
            is_blue = hue_in_range(hue, 140, 200)
            is_valid_color = is_red or is_blue
            
            now_ms = timer.time(vex.MSEC)
            
            if is_valid_color and not in_pulse:
                if last_pulse_time_ms is None or (now_ms - last_pulse_time_ms) >= min_separation_ms:
                    pulses_detected += 1
                    last_pulse_time_ms = now_ms
                    if pulses_detected >= 2:
                        drive_thread.stop()
                        self.chassis.stop()
                        break
                in_pulse = True
            elif (not is_valid_color) and in_pulse:
                in_pulse = False
            
            if pulses_detected > 2:
                drive_thread.stop()
                self.chassis.stop()
                break
                
            print("hue: " + str(hue) + ", is_valid_color: " + str(is_valid_color))
            print("pulses_detected: " + str(pulses_detected))
            
            vex.wait(10, vex.MSEC)
        drive_thread.stop()
        self.chassis.stop()
        
        return pulses_detected >= 2
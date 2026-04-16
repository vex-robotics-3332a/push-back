import vex
import math

class DriveWrapper:
    def __init__(self,
                left_motor_group: tuple,
                right_motor_group: tuple,
                left_ignore: tuple,
                right_ignore: tuple,
                wheel_diameter: float,
                gear_ratio: float,
                linear_axis_joystick: any,
                angular_axis_joystick: any,
                brake_mode: vex.BrakeType = vex.BrakeType.COAST
                ) -> None:
        self.left_motor_group = left_motor_group
        self.right_motor_group = right_motor_group
        self.left_ignore = left_ignore
        self.right_ignore = right_ignore
        self.wheel_diameter = wheel_diameter

        #gear_ratio is input/output, or gear the motor is connected to / gear the wheel is connected to
        self.gear_ratio = gear_ratio
        self.brake_mode = brake_mode

        #controller vel values
        self.linear_opcontrol = 0
        self.angular_opcontrol = 0

        #currently only supports single and double stick arcade
        self.linear_axis = linear_axis_joystick
        self.angular_axis = angular_axis_joystick
        #(You're weird if you use tank drive /srs)

        #Internal (You probably don't have to change)
        self.deadband_range = 2

        for motor in self.left_motor_group:
            motor.set_stopping(self.brake_mode)
        
        for motor in self.right_motor_group:
            motor.set_stopping(self.brake_mode)

    def set_brake_mode(self, brake_mode):
        self.brake_mode = brake_mode
        for motor in self.left_motor_group:
            motor.set_stopping(self.brake_mode)
        
        for motor in self.right_motor_group:
            motor.set_stopping(self.brake_mode)
    
    def get_left_degrees(self) -> float:
        total = 0
        for motor_index in range(len(self.left_motor_group)):
            if motor_index in self.left_ignore:
                continue
            total += self.left_motor_group[motor_index].position(vex.DEGREES)
        return total / (len(self.left_motor_group) - len(self.left_ignore))

    def get_right_degrees(self) -> float:
        total = 0
        for motor_index in range(len(self.right_motor_group)):
            if motor_index in self.right_ignore:
                continue
            total += self.right_motor_group[motor_index].position(vex.DEGREES)
        return total / (len(self.right_motor_group) - len(self.right_ignore))


    def get_left_distance_traveled(self) -> float:
        return (self.get_left_degrees()/360) * self.gear_ratio * (self.wheel_diameter * math.pi)

    def get_right_distance_traveled(self) -> float:
        return (self.get_right_degrees()/360) * self.gear_ratio * (self.wheel_diameter * math.pi)

    def get_left_velocity(self) -> float:
        total = 0
        for motor_index in range(len(self.left_motor_group)):
            if motor_index in self.left_ignore:
                continue
            total += self.left_motor_group[motor_index].velocity(vex.PERCENT)
        return total / (len(self.left_motor_group) - len(self.left_ignore))

    def get_right_velocity(self) -> float:
        total = 0
        for motor_index in range(len(self.right_motor_group)):
            if motor_index in self.right_ignore:
                continue
            total += self.right_motor_group[motor_index].velocity(vex.PERCENT)
        return total / (len(self.right_motor_group) - len(self.right_ignore))

    

    def stop_left(self) -> None:
        for motor in self.left_motor_group:
            motor.stop()
    
    def stop_right(self) -> None:
        for motor in self.right_motor_group:
            motor.stop()

    def get_controller_axis_values(self) -> tuple[float, float]:
        linear_vel = self.linear_axis.position()
        angular_vel = self.angular_axis.position()

        return linear_vel, angular_vel

    def spin_left_v(self, power_percent) -> None:
        for motor in self.left_motor_group:
            motor.spin(vex.FORWARD, power_percent/100 * 12.7, vex.VOLT)
    
    def spin_right_v(self, power_percent) -> None:
        for motor in self.right_motor_group:
            motor.spin(vex.FORWARD, power_percent/100 * 12.7, vex.VOLT)
    
    def spin_left(self, power_percent) -> None:
        for motor in self.left_motor_group:
            motor.spin(vex.FORWARD, power_percent, vex.PERCENT)
    
    def spin_right(self, power_percent) -> None:
        for motor in self.right_motor_group:
            motor.spin(vex.FORWARD, power_percent, vex.PERCENT)

    def op_control(self) -> None:
        linear_vel, angular_vel = self.get_controller_axis_values()
        left_speed = linear_vel + angular_vel
        right_speed = linear_vel - angular_vel
        # print("Left speed: " + str(left_speed) + " Right speed: " + str(right_speed))

        if abs(left_speed) < self.deadband_range:
            self.stop_left()
        else:
            self.spin_left(left_speed)

        if abs(right_speed) < self.deadband_range:
            self.stop_right()
        else:
            self.spin_right(right_speed)
    
    #For odom
        
    def position(self):
        return (self.get_left_degrees() + self.get_right_degrees()) / 2
    
    def reset_position(self):
        for motor in self.left_motor_group:
            motor.reset_position()
        for motor in self.right_motor_group:
            motor.reset_position()
    
    #For physics project
    def get_left_torque(self):
        total_torque = 0
        for motor in self.left_motor_group: 
            total_torque += motor.torque() * motor.efficiency()/100
        return total_torque / len(self.left_motor_group)
    
    def get_right_torque(self):
        total_torque = 0
        for motor in self.right_motor_group:
            total_torque += motor.torque()
        return total_torque / len(self.right_motor_group)
    
    def get_velocity_SI_units(self) -> float:
        #for physics project
        #TODO: one of the motors is FUCKED rn
        left_vel = 0
        for motor in self.left_motor_group:
            left_vel += motor.velocity(vex.RPM)
        left_vel /= len(self.left_motor_group)
        right_vel = 0
        for motor in self.right_motor_group:
            right_vel += motor.velocity(vex.RPM)
        right_vel /= len(self.right_motor_group)

        return (left_vel + right_vel)/(2 * 60) * (self.wheel_diameter/39.37 * math.pi) #Frequency * circumference to get m/s
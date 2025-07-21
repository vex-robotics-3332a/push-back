import vex
import math

class DriveWrapper:
    def __init__(self,
                left_motor_group: vex.MotorGroup,
                right_motor_group: vex.MotorGroup,
                wheel_diameter: float,
                gear_ratio: float,
                linear_axis_joystick: any,
                angular_axis_joystick: any,
                brake_mode: vex.BrakeType = vex.BrakeType.COAST
                ) -> None:
        self.left_motor_group = left_motor_group
        self.right_motor_group = right_motor_group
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
        self.deadband_range = 0.5

        self.left_motor_group.set_stopping(self.brake_mode)
        self.right_motor_group.set_stopping(self.brake_mode)
        self.left_motor_group.set_velocity(100, vex.PERCENT)
        self.right_motor_group.set_velocity(100, vex.PERCENT)

    def get_left_distance_traveled(self) -> float:
        wheel_circumference = self.wheel_diameter * math.pi
        return (self.left_motor_group.position(vex.DEGREES)/360) * self.gear_ratio * wheel_circumference 

    def get_right_distance_traveled(self) -> float:
        wheel_circumference = self.wheel_diameter * math.pi
        return (self.right_motor_group.position(vex.DEGREES)/360) * wheel_circumference

    def stop(self) -> None:
        self.left_motor_group.stop()
        self.right_motor_group.stop()

    def get_controller_axis_values(self) -> tuple[float, float]:
        linear_vel = self.linear_axis.position()
        angular_vel = self.angular_axis.position()

        return linear_vel, angular_vel

    def op_control(self) -> None:
        linear_vel, angular_vel = self.get_controller_axis_values()
        
        if abs(linear_vel) < self.deadband_range or abs(angular_vel) < self.deadband_range:
            #In deadband range, stop drive
            self.stop()
            return
        
        left_speed = linear_vel + angular_vel
        right_speed = linear_vel - angular_vel

        self.left_motor_group.spin(vex.FORWARD, left_speed, vex.PERCENT)
        self.right_motor_group.spin(vex.FORWARD, right_speed, vex.PERCENT)
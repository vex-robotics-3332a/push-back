from main import intake
import vex
from subsystems.intake import IntakeStates
class HoodStates:
    OPEN = "OPEN"
    CLOSED = "CLOSED"

class Hood:
    def __init__(self, hood):
        self.hood = hood
        self.hood_state = HoodStates.CLOSED

    def open(self):
        self.hood.set(True)
        self.hood_state = HoodStates.OPEN

    def close(self):
        self.hood.set(False)
        self.hood_state = HoodStates.CLOSED
    
    def toggle(self):
        if self.hood_state == HoodStates.OPEN:
            self.close()
        else:
            self.open()
    
    def regulate_intake_speed(self):
        #point of this is intake doesn't burn itself out when the blocker is closed
        last_100_scoring_torque = [0]*100
        #python stacks or something
        hood_stopped = False
        while True:
            intake_state = intake.get_state()
            if self.hood_state == HoodStates.CLOSED and intake_state == IntakeStates.LONG_GOAL:
                if hood_stopped:
                    intake.spin_scoring_stage(10)
                
                scoring_torque = intake.scoring_stage_motor.torque()
                second_stage_torque = intake.second_stage_motor.torque()
                last_100_scoring_torque.append(scoring_torque)
                last_100_scoring_torque.pop(0)

                if sum(last_100_scoring_torque)/100 > 0.55:
                    hood_stopped = True
                
                
                if second_stage_torque > 0.5:
                    intake.spin_second_stage(-20)
                    vex.wait(75)
                    intake.spin_second_stage(100)


            elif self.hood_state == HoodStates.OPEN and intake_state == IntakeStates.LONG_GOAL:
                intake.spin_scoring_stage(100)
                hood_stopped = False

            elif intake_state != IntakeStates.LONG_GOAL:
                hood_stopped = False
            vex.wait(10, vex.MSEC)
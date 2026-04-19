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
        hood_stopped = False
        previous_intake_state = IntakeStates.OFF
        while True:
            intake_state = intake.get_state()
            if intake_state != previous_intake_state:
                vex.wait(400)

            if self.hood_state == HoodStates.CLOSED and intake_state == IntakeStates.LONG_GOAL:
                if hood_stopped:
                    intake.spin_scoring_stage(10)
                second_stage_torque = intake.second_stage_motor.torque()
                first_stage_torque = intake.first_stage_motor.torque()
                first_stage_velocity = intake.first_stage_motor.velocity()

                if first_stage_torque > 0.4 or first_stage_velocity < 25:
                    intake.stop_intake()
                    intake.spin_second_stage(-20)
                    intake.spin_first_stage(-30)
                    vex.wait(125)
                    if intake_state == IntakeStates.LONG_GOAL:
                        intake.score_long_goal()
                        vex.wait(300)

                if second_stage_torque > 0.5:
                    intake.spin_second_stage(-20)
                    vex.wait(75)
                    if intake_state == IntakeStates.LONG_GOAL:
                        intake.spin_second_stage(100)
                
                


            elif self.hood_state == HoodStates.OPEN and intake_state == IntakeStates.LONG_GOAL:
                intake.spin_scoring_stage(100)
                hood_stopped = False

            elif intake_state != IntakeStates.LONG_GOAL:
                hood_stopped = False
            previous_intake_state = intake_state
            vex.wait(10, vex.MSEC)
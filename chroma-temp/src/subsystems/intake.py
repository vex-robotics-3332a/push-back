import vex

class Intake:
    def __init__(self, first_stage, second_stage, scoring_stage):
        self.first_stage_motor = first_stage #reverse
        self.second_stage_motor = second_stage #forward
        self.scoring_stage_motor = scoring_stage #forward
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.intake_on = False

        self.brake_mode = vex.BrakeType.HOLD

    def set_brake_mode(self, brake_mode):
        self.brake_mode = brake_mode
        self.first_stage_motor.set_stopping(self.brake_mode)
        self.second_stage_motor.set_stopping(self.brake_mode)
        self.scoring_stage_motor.set_stopping(self.brake_mode)
    
    def score_long_goal(self):
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.first_stage_motor.spin(vex.FORWARD, self.first_stage_velocity, vex.PERCENT)
        self.second_stage_motor.spin(vex.FORWARD, self.second_stage_velocity, vex.PERCENT)
        self.scoring_stage_motor.spin(vex.FORWARD, self.scoring_stage_velocity, vex.PERCENT)
    
    def score_high_goal(self):
        self.scoring_stage_velocity = 50
        self.second_stage_velocity = 100
        self.first_stage_velocity = 100

        self.first_stage_motor.spin(vex.FORWARD, self.first_stage_velocity, vex.PERCENT)
        self.second_stage_motor.spin(vex.FORWARD, self.second_stage_velocity, vex.PERCENT)
        self.scoring_stage_motor.spin(vex.REVERSE, self.scoring_stage_velocity, vex.PERCENT)
    
    def score_low_goal(self):
        self.first_stage_velocity = 60
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.first_stage_motor.spin(vex.REVERSE, self.first_stage_velocity, vex.PERCENT)
        self.second_stage_motor.spin(vex.REVERSE, self.second_stage_velocity, vex.PERCENT)
        self.scoring_stage_motor.spin(vex.REVERSE, self.scoring_stage_velocity, vex.PERCENT)
    
    def stop_intake(self):
        self.first_stage_motor.stop()
        self.second_stage_motor.stop()
        self.scoring_stage_motor.stop()

    def toggle_long_goal(self):
        if not self.intake_on:
            self.score_long_goal()
            self.intake_on = True
        else:
            self.intake_on = False
            self.stop_intake()
    
    def toggle_high_goal(self):
        if not self.intake_on:
            self.score_high_goal()
            self.intake_on = True
        else:
            self.intake_on = False
            self.stop_intake()
    
    def toggle_low_goal(self):
        if not self.intake_on:
            self.score_low_goal()
            self.intake_on = True
        else:
            self.intake_on = False
            self.stop_intake()
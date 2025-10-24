import vex

class Intake:
    def __init__(self, first_stage: vex.Motor, second_stage: vex.Motor, scoring_stage: vex.Motor):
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

        self.intake_on = True
    
    def score_high_goal(self):
        self.scoring_stage_velocity = 30
        self.second_stage_velocity = 100
        self.first_stage_velocity = 100

        self.first_stage_motor.spin(vex.FORWARD, self.first_stage_velocity, vex.PERCENT)
        self.second_stage_motor.spin(vex.FORWARD, self.second_stage_velocity, vex.PERCENT)
        self.scoring_stage_motor.spin(vex.REVERSE, self.scoring_stage_velocity, vex.PERCENT)

        self.intake_on = True
    
    def score_low_goal(self):
        self.first_stage_velocity = 60
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.first_stage_motor.spin(vex.REVERSE, self.first_stage_velocity, vex.PERCENT)
        self.second_stage_motor.spin(vex.REVERSE, self.second_stage_velocity, vex.PERCENT)
        self.scoring_stage_motor.spin(vex.REVERSE, self.scoring_stage_velocity, vex.PERCENT)

        self.intake_on = True
    
    def stop_intake(self):
        self.first_stage_motor.stop()
        self.second_stage_motor.stop()
        self.scoring_stage_motor.stop()
        self.intake_on = False

    def toggle_long_goal(self):
        if not self.intake_on:
            self.score_long_goal()
        else:
            self.stop_intake()
    
    def toggle_high_goal(self):
        if not self.intake_on:
            self.score_high_goal()
        else:
            self.stop_intake()
    
    def toggle_low_goal(self):
        if not self.intake_on:
            self.score_low_goal()
        else:
            self.stop_intake()
    
    def unjam_mid_stage(self, hood):
        while True:
            second_stage_vel = self.second_stage_motor.velocity()
            # print("vel: " + str(second_stage_vel))
            is_hood_open = hood.is_open
            if is_hood_open and self.intake_on and abs(second_stage_vel) < 50 and second_stage_vel != 0:
                # print("running antijam")
                self.second_stage_motor.spin(vex.FORWARD, (abs(second_stage_vel)/second_stage_vel * -100), vex.PERCENT)
                vex.wait(100, vex.MSEC)
                self.second_stage_motor.spin(vex.FORWARD, 100, vex.PERCENT)
            vex.wait(10, vex.MSEC)

import vex
class IntakeStates:
    # pseudo-enum: class attributes allow static access, e.g., IntakeStates.OFF
    HIGH_GOAL = "HIGH_GOAL"
    LOW_GOAL = "LOW_GOAL"
    LONG_GOAL = "LONG_GOAL"
    LOW_VEL_LONG_GOAL = "LOW_VEL_LONG_GOAL"
    OFF = "OFF"
    EJECT = "EJECT"


class Intake:
    def __init__(self, first_stage: vex.Motor, second_stage: vex.Motor, scoring_stage: vex.Motor):
        self.first_stage_motor = first_stage #reverse
        self.second_stage_motor = second_stage #forward
        self.scoring_stage_motor = scoring_stage #forward
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.intake_mode = IntakeStates.OFF

        self.brake_mode = vex.BrakeType.HOLD
    
    def get_scoring_stage_pos(self):
        return self.scoring_stage_motor.position()

    def spin_first_stage(self, percent, units=vex.PERCENT):
        if units == vex.PERCENT:
            self.first_stage_motor.spin(vex.FORWARD, percent, vex.PERCENT)
        elif units == vex.VOLT:
            self.first_stage_motor.spin(vex.FORWARD, percent * 12 / 100, vex.VOLT)

    def spin_second_stage(self, percent, units=vex.PERCENT):
        if units == vex.PERCENT:
            self.second_stage_motor.spin(vex.FORWARD, percent, vex.PERCENT)
        elif units == vex.VOLT:
            self.second_stage_motor.spin(vex.FORWARD, percent * 12 / 100, vex.VOLT)

    def spin_scoring_stage(self, percent, units=vex.PERCENT):
        if units == vex.PERCENT:
            self.scoring_stage_motor.spin(vex.REVERSE, percent, vex.PERCENT)
        elif units == vex.VOLT:
            self.scoring_stage_motor.spin(vex.REVERSE, percent * 12 / 100, vex.VOLT)
    
    def get_state(self):
        return self.intake_mode
    
    def stop_intake(self):
        self.first_stage_motor.stop()
        self.second_stage_motor.stop()
        self.scoring_stage_motor.stop()
        self.intake_mode = IntakeStates.OFF


    def set_brake_mode(self, brake_mode):
        self.brake_mode = brake_mode
        self.first_stage_motor.set_stopping(self.brake_mode)
        self.second_stage_motor.set_stopping(self.brake_mode)
        self.scoring_stage_motor.set_stopping(self.brake_mode)
    
    def score_long_goal(self):
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

        self.intake_mode = IntakeStates.LONG_GOAL
    
    def score_long_goal_volts(self):
        self.intake_mode = IntakeStates.LONG_GOAL
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.spin_first_stage(self.first_stage_velocity, vex.VOLT)
        self.spin_second_stage(self.second_stage_velocity, vex.VOLT)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def low_vel_long_goal(self):
        self.intake_mode = IntakeStates.LOW_VEL_LONG_GOAL
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

        vex.wait(200, vex.MSEC)
        self.first_stage_velocity = 100
        self.second_stage_velocity = 100
        self.scoring_stage_velocity = 85

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(300, vex.MSEC)
        self.first_stage_velocity = 100
        self.second_stage_velocity = 90
        self.scoring_stage_velocity = 65

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(450, vex.MSEC)
        self.first_stage_velocity = 100
        self.second_stage_velocity = 45
        self.scoring_stage_velocity = 50

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

    
    def score_low_goal(self):
        self.intake_mode = IntakeStates.LOW_GOAL

        self.first_stage_velocity = -35
        self.second_stage_velocity = -100
        self.scoring_stage_velocity = 20

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(200)


        self.first_stage_velocity = -30
        self.second_stage_velocity = -100
        self.scoring_stage_velocity = -20

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(600)

        self.first_stage_velocity = -25
        self.second_stage_velocity = -100
        self.scoring_stage_velocity = -100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(750)
        
        self.first_stage_velocity = -20
        self.second_stage_velocity = -100
        self.scoring_stage_velocity = -60

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)


        self.intake_mode = IntakeStates.LOW_GOAL
    
    def score_high_goal_skills(self):
        self.intake_mode = IntakeStates.HIGH_GOAL
        self.scoring_stage_velocity = 20
        self.second_stage_velocity = -100
        self.first_stage_velocity = -85

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

        vex.wait(250, vex.MSEC)
        self.scoring_stage_velocity = -50
        self.second_stage_velocity = 0
        self.first_stage_velocity = 0   

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

        vex.wait(75, vex.MSEC)

        self.scoring_stage_velocity = -45
        self.second_stage_velocity = 55
        self.first_stage_velocity = 100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(400, vex.MSEC)
        self.scoring_stage_velocity = -35
        self.second_stage_velocity = 50
        self.first_stage_velocity = 80

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(500, vex.MSEC)
        self.scoring_stage_velocity = -30
        self.second_stage_velocity = 45
        self.first_stage_velocity = 70

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(900)
        self.scoring_stage_velocity = -25
        self.second_stage_velocity = 40
        self.first_stage_velocity = 55

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(300)
        self.scoring_stage_velocity = -20
        self.second_stage_velocity = 35
        self.first_stage_velocity = 45

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def eject_sequence(self):
        previous_mode = self.intake_mode
        self.intake_mode = IntakeStates.EJECT
        self.scoring_stage_velocity = -100
        self.second_stage_velocity = -30
        self.first_stage_velocity = -30

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(350, vex.MSEC)
        self.intake_mode = previous_mode
        if self.intake_mode == IntakeStates.LONG_GOAL:
            self.score_long_goal()
        elif self.intake_mode == IntakeStates.HIGH_GOAL:
            self.score_high_goal_skills()
        elif self.intake_mode == IntakeStates.LOW_GOAL:
            self.score_low_goal()
        else:
            self.stop_intake()
    
    def high_vel_high_goal(self):
        self.intake_mode = IntakeStates.HIGH_GOAL
        self.scoring_stage_velocity = -60
        self.second_stage_velocity = -100
        self.first_stage_velocity = -100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(200, vex.MSEC)
        self.stop_intake()
        self.scoring_stage_velocity = -60
        self.second_stage_velocity = 80
        self.first_stage_velocity = 100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def keep_high_goal(self):
        self.scoring_stage_velocity = 10
        self.second_stage_velocity = -40
        self.first_stage_velocity = -80

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(200)
        self.scoring_stage_velocity = -20
        self.second_stage_velocity = -10
        self.first_stage_velocity = -80

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def high_vel_keep_high_goal(self):
        self.scoring_stage_velocity = 40
        self.second_stage_velocity = -100
        self.first_stage_velocity = -100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def actually_keep_high_goal(self):
        self.scoring_stage_velocity = 100
        self.second_stage_velocity = -100
        self.first_stage_velocity = -100

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def score_high_goal_without_reverse(self):
        self.intake_mode = IntakeStates.HIGH_GOAL
        self.scoring_stage_velocity = -20
        self.second_stage_velocity = 30
        self.first_stage_velocity = 70

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
    
    def score_low_goal_match(self):
        self.intake_mode = IntakeStates.LOW_GOAL
        self.scoring_stage_velocity = 20
        self.second_stage_velocity = -80
        self.first_stage_velocity = -50

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)
        vex.wait(140, vex.MSEC)
        if self.intake_mode != IntakeStates.LOW_GOAL:
            return
        self.scoring_stage_velocity = -100
        self.second_stage_velocity = -80
        self.first_stage_velocity = -60

        self.spin_first_stage(self.first_stage_velocity)
        self.spin_second_stage(self.second_stage_velocity)
        self.spin_scoring_stage(self.scoring_stage_velocity)

    def toggle_long_goal(self):
        if self.intake_mode != IntakeStates.OFF:
            self.stop_intake()
        else:
            self.score_long_goal_volts()
    
    def toggle_high_goal(self):
        if self.intake_mode != IntakeStates.OFF:
            self.stop_intake()
        else:
            self.high_vel_high_goal()
    
    def toggle_low_goal(self):
        if self.intake_mode != IntakeStates.OFF:
            self.stop_intake()
        else:   
            self.score_low_goal_match()

class IntakeSorter:
    def __init__(self, intake: Intake, long_goal_sorter: vex.Optical, high_goal_sorter: vex.Optical, alliance_color: vex.Color):
        self.intake = intake
        self.long_goal_sorter = long_goal_sorter
        self.high_goal_sorter = high_goal_sorter
        self.alliance_color = alliance_color
        # self.long_goal_sorter.integration_time(10)
        self.high_goal_sorter.integration_time(10)
        self.long_goal_sorter.set_light(100)
        self.high_goal_sorter.set_light(100)

    def set_alliance_color(self, alliance_color: vex.Color):
        self.alliance_color = alliance_color
    
    def get_opposite_alliance_color(self):
        if self.alliance_color == vex.Color.RED:
            return vex.Color.BLUE
        elif self.alliance_color == vex.Color.BLUE:
            return vex.Color.RED
    
    def intake_stopped(self):
        return self.intake.intake_mode == IntakeStates.OFF
    
    def sort_long_goal(self):
        # base macro, runs when optical detects opposite alliance color
        timer = vex.Timer()
        start_time = timer.time(vex.MSEC)
        initial_pos = self.intake.get_scoring_stage_pos()
        self.intake.spin_scoring_stage(-100)
        while True:
            if self.intake_stopped() or timer.time(vex.MSEC) - start_time > 500:
                self.intake.stop_intake()
                break
            if abs(initial_pos - self.intake.get_scoring_stage_pos()) > 200:
                self.intake.score_long_goal()
                break
            vex.wait(10, vex.MSEC)
    
    def sort_high_goal(self):
        timer = vex.Timer()
        start_time = timer.time(vex.MSEC)
        initial_pos = self.intake.get_scoring_stage_pos()
        self.intake.spin_second_stage(0)
        self.intake.spin_scoring_stage(100)
        while True:
            if self.intake_stopped() or timer.time(vex.MSEC) - start_time > 500:
                self.intake.stop_intake()
                break
            if abs(initial_pos - self.intake.get_scoring_stage_pos()) > 300:
                self.intake.score_high_goal_without_reverse()
                break
            vex.wait(10, vex.MSEC)

    def sort(self):
        while True:
            if self.long_goal_sorter.color() == self.get_opposite_alliance_color():
                if self.intake.intake_mode == IntakeStates.LONG_GOAL:
                    self.sort_long_goal()
                elif self.intake.intake_mode == IntakeStates.HIGH_GOAL:
                    self.sort_high_goal()
                # no sorter for low goal
            vex.wait(10, vex.MSEC)
    
    def wait_until_opposite_color(self, timeout):
        timer = vex.Timer()
        start_time = timer.time()
        while True:
            if self.long_goal_sorter.color() == self.get_opposite_alliance_color() or (timer.time() - start_time) > timeout:
                return
            else:
                vex.wait(10, vex.MSEC)
        
    def wait_until_color(self, color: vex.Color, timeout):
        timer = vex.Timer()
        start_time = timer.time()
        while True:
            if self.long_goal_sorter.color() == color or (timer.time() - start_time) > timeout:
                return
            else:
                vex.wait(10, vex.MSEC)
    
    def wait_until_opposite_alliance_high_goal(self, timeout):
        timer = vex.Timer()
        start_time = timer.time()
        while True:
            if self.high_goal_sorter.color() == self.get_opposite_alliance_color() or (timer.time() - start_time) > timeout:
                return
            else:
                vex.wait(10, vex.MSEC)
    
    def wait_until_color_high_goal(self, color: vex.Color, timeout):
        timer = vex.Timer()
        start_time = timer.time()
        while True:
            if self.high_goal_sorter.color() == color or (timer.time() - start_time) > timeout:
                return
            else:
                vex.wait(3, vex.MSEC)
    
class IntakeLift:
    def __init__(self, lift):
        self.lift = lift
        self.lifted = False

    def up(self):
        self.lifted = True
        self.lift.set(True)

    def down(self):
        self.lifted = False
        self.lift.set(False)
    
    def high_goal_up(self):
        self.up()
        vex.wait(1000)
        self.down()
    
    def toggle(self):
        if self.lifted:
            self.down()
        else:
            self.up()
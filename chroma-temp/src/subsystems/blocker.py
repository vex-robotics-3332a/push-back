class Blocker:
    def __init__(self, left_wing, right_wing):
        self.left_wing = left_wing
        self.right_wing = right_wing
        self.extended = False
        
    def extend_left(self):
        self.left_wing.set(True)
    
    def extend_right(self):
        self.right_wing.set(True)
    
    def retract_left(self):
        self.left_wing.set(False)
    
    def retract_right(self):
        self.right_wing.set(False)

    def extend(self):
        self.extend_left()
        self.extend_right()
        self.extended = True

    def retract(self):
        self.retract_left()
        self.retract_right()
        self.extended = False
    
    def toggle(self):
        if self.extended:
            self.retract()
        else:
            self.extend()
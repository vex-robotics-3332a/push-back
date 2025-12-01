class DescoreStates:
    OPEN = "OPEN"
    CLOSED = "CLOSED"

class Descore:
    def __init__(self, descore):
        self.descore = descore
        self.descore_state = DescoreStates.CLOSED

    def extend(self):
        self.descore.set(True)
        self.descore_state = DescoreStates.OPEN

    def retract(self):
        self.descore.set(False)
        self.descore_state = DescoreStates.CLOSED
    
    def toggle(self):
        if self.descore_state == DescoreStates.OPEN:
            self.retract()
        else:
            self.extend()
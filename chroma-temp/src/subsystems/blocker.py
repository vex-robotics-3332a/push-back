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
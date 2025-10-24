class Descore:
    def __init__(self, descore):
        self.descore = descore
        self.is_open = False

    def extend(self):
        self.descore.set(True)
        self.is_open = True

    def retract(self):
        self.descore.set(False)
        self.is_open = False
    
    def toggle(self):
        if self.is_open:
            self.retract()
        else:
            self.extend()
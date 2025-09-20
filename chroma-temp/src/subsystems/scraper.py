class Scraper:
    def __init__(self, piston):
        self.piston = piston
        self.extended = False

    def extend(self):
        self.piston.set(True)
        self.extended = True
        
    def retract(self):
        self.piston.set(False)
        self.extended = False
    
    def toggle(self):
        if self.extended:
            self.retract()
            self.extended = False
        else:
            self.extend()
            self.extended = True
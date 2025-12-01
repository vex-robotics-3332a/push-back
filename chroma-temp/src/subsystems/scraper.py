class ScraperStates:
    OPEN = "OPEN"
    CLOSED = "CLOSED"

class Scraper:
    def __init__(self, piston):
        self.piston = piston
        self.scraper_state = ScraperStates.CLOSED

    def extend(self):
        self.piston.set(True)
        self.scraper_state = ScraperStates.OPEN
        
    def retract(self):
        self.piston.set(False)
        self.scraper_state = ScraperStates.CLOSED
    
    def toggle(self):
        if self.scraper_state == ScraperStates.OPEN:
            self.retract()
        else:
            self.extend()
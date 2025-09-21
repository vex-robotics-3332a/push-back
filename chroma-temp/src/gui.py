import vex

class GUI:
    def __init__(self, brain: vex.Brain):
        self.brain = brain
        self.screen = brain.screen
    
    def set_font(self, font: vex.FontType):
        self.screen.set_font(font)
    
    def print(self, text: str):
        self.screen.print(text)
    
    def print_at(self, text: str, x: int, y: int):
        self.screen.print_at(text, x, y)
    
    def clear(self):
        self.screen.clear()
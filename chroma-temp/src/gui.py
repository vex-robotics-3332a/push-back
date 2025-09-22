import vex

class GUI:
    def __init__(self, brain: vex.Brain):
        self.brain = brain

        self.to_render = {}

    def add_to_render(self, item_to_render, key: str):
        self.to_render[key] = item_to_render
    
    def remove_from_render(self, key: str):
        self.to_render.pop(key)
    
    def update_infoboxes(self):
        for to_render in self.to_render.values():
            if isinstance(to_render, InfoBox):
                to_render.update_value()
    
    def set_font(self, font: vex.FontType):
        self.brain.screen.set_font(font)
    
    def print(self, text: str):
        self.brain.screen.print(text)
    
    def print_at(self, text: str, x: int, y: int):
        self.brain.screen.print_at(text, x=x, y=y)
    

    def render_task(self):
        while True:
            self.update_infoboxes()
            for to_render in self.to_render.values():
                to_render.render()
            self.brain.screen.render()
            vex.wait(10, vex.MSEC)
    
    def clear(self):
        self.screen.clear()


class InfoBox:
    def __init__(self, tag: str, xy: tuple[int, int], value_function, gui: GUI,tag_color=vex.Color.BLUE, tag_size=vex.FontType.PROP20):
        self.tag = tag
        self.tag_color = tag_color
        self.tag_size = tag_size
        self.value_function = value_function
        self.value = self.value_function()
        self.gui = gui

        self.x_scale = 15
        self.y_scale = 20

        self.x = xy[0] * self.x_scale
        self.y = xy[1] * self.y_scale

    def render(self):
        self.gui.print_at(self.tag + ": " + str(self.value), self.x, self.y)
    
    def update_value(self):
        self.value = self.value_function()

    def set_value(self, value: float):
        self.value = value
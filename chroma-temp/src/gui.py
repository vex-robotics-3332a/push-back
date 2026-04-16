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
    
    def update_buttons(self):
        for to_render in self.to_render.values():
            if isinstance(to_render, Button):
                to_render.check_pressed()
    
    def set_font(self, font: vex.FontType):
        self.brain.screen.set_font(font)
    
    def print(self, text: str):
        self.brain.screen.print(text)
    
    def print_at(self, text: str, x: int, y: int):
        self.brain.screen.print_at(text, x=x, y=y)
    
    def clear_row(self, row):
        self.brain.screen.clear_row(row)

    def clear(self):
        self.brain.screen.clear_screen()

    def render_task(self):
        while True:
            self.clear()
            self.update_buttons()
            self.update_infoboxes()
            for to_render in self.to_render.values():
                to_render.render()
            self.brain.screen.render()
            #to stop potential tracking issue?
            vex.wait(50, vex.MSEC)
    

class Rectangle:
    def __init__(self,
                width,
                height,
                fill_color,
                border_color,
                gui: GUI) -> None:
        self.width = width
        self.height = height
        self.fill_color = fill_color
        self.border_color = border_color
        self.gui = gui
    
    def render(self, x, y):
        self.gui.brain.screen.set_pen_color(self.border_color)
        self.gui.brain.screen.draw_rectangle(x, y, self.width, self.height, self.fill_color)


class InfoBox:
    def __init__(self, tag: str, xy: tuple[int, int], value_function, gui: GUI,tag_color=vex.Color.WHITE, tag_size=vex.FontType.PROP20):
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
        #todo: seperate tag and value colors
        self.gui.brain.screen.set_pen_color(self.tag_color)

        #clear text box
        self.gui.clear_row(self.x)
        self.gui.print_at(self.tag + ": " + str(self.value), self.x, self.y)
    
    def update_value(self):
        self.value = self.value_function()

    def set_value(self, value: float):
        self.value = value
    

class Button:
    def __init__(self, text:str, color:vex.Color, xy:tuple[int, int], wh:tuple[int, int], gui:GUI, callback, controller_button=None):

        x_scale = 15
        y_scale = 20

        self.x = xy[0] * x_scale
        self.y = xy[1] * y_scale

        self.text = text
        self.color = color
        self.xy = xy #x, y
        self.wh = wh #width, height
        self.gui = gui
        self.callback = callback
        self.controller_button = controller_button

        self.button_pressed_last_cycle = False
        self.was_pressing = False
    
    def render(self):
        self.gui.brain.screen.set_pen_color(self.color)
        self.gui.brain.screen.set_fill_color(self.color)
        if self.button_pressed_last_cycle:
            border_color = vex.Color.BLACK
        else:
            border_color = self.color
        button_rect = Rectangle(self.wh[0], self.wh[1], self.color, border_color, self.gui)
        button_rect.render(self.xy[0], self.xy[1])
        self.gui.print_at(self.text, self.xy[0] + self.wh[0] // 2, self.xy[1] + self.wh[1] // 2)
    
    def check_pressed(self):
        # If a controller button is provided, use it; otherwise, nothing to do

        x_pos = self.gui.brain.screen.x_position()
        y_pos = self.gui.brain.screen.y_position()
        inside = (
            x_pos >= self.xy[0]
            and x_pos <= self.xy[0] + self.wh[0]
            and y_pos >= self.xy[1]
            and y_pos <= self.xy[1] + self.wh[1]
        )
        pressing = self.gui.brain.screen.pressing()

        if inside and pressing and not self.was_pressing:
            self.callback()

        # For rendering, show pressed color only while the controller button is down
        self.button_pressed_last_cycle = pressing
        self.was_pressing = pressing

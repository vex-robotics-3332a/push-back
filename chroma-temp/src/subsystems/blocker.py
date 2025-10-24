class Hood:
    def __init__(self, hood):
        self.hood = hood
        self.is_open = False

    def open(self):
        self.hood.set(True)
        self.is_open = True

    def close(self):
        self.hood.set(False)
        self.is_open = False
    
    def toggle(self):
        if self.is_open:
            self.close()
        else:
            self.open()
# Basic data class used to synch two threads

class NetData:
    def __init__(self, value):
        self.T = value.copy()
        self.stop = False

    def set_updated_value(self, value):
        self.T = value.copy()

    def get_updated_goal(self):
        return self.T.copy()
    
    def stop_mover(self):
        self.stop = True
    
    def stop_flat(self):
        return self.stop
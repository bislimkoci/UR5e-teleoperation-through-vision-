import threading
import time
from ai_detection_thread import AI_detection_thread


class Filter_regulator_controller_thread(threading.Thread):
    """Filter and regulator class
    
        This class will get input from the camera to get the normalized x, y and z coordinates.

        It will filter the input received from ai_detection_thread and then use the ur_simple_control package to control the robot.
    """


    def __init__(self, ai : AI_detection_thread):

        """
        Parameters

        ai : AI_detection_thread
            used to get latest hand  coordinates
        
            
        """

        super().__init__()
        
        self.x = 0
        self.y = 0
        self.z = 0

        self.ai = ai;

        self.running = True

        pass    


    "Thread will run"
    def run(self):

        while self.running:
            time.sleep(0.5)
            x, y, z = self.ai.get_coordinates()

            x, y, z = self._filter_coord(x, y ,z)

            #After the filter we do our robust checks so that it does not hit the table when we send our signal.
            #Might have to move the "regulation" to another thread but start here and if it takes too long we can move it

            print(f"x={x}, y={y}, z={z}")


    """
    Filter

    Very simple low-pass filter, have to change this
    
    """
    def _filter_coord(self, x: float, y: float, z:float) -> tuple[float, float, float]:
        val = 0.8
        
        filtered_x = x * val + self.x * (1 - val) 
        filtered_y = y * val + self.y * (1 - val)
        filtered_z = z * val + self.z * (1 - val) 
        
        self.x = filtered_x
        self.y = filtered_y
        self.z = filtered_z

        return (filtered_x, filtered_y , filtered_z);

    """
    used for stopping the thread
    """
    def stop(self):
        self.running = False



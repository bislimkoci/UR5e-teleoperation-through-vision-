import numpy as np
import math

# main controller class responsible for sending updated movement actions to the robot.

class Controller:
    def __init__(self, net_data, cfg, robot, T):
        self.T = T.copy()
        self.net_data = net_data
        self.cfg = cfg
        self.robot = robot

        self.alpha = 1
        self.reduced_movement = 0.5

        self.inX = 0
        self.inY = 0
        self.inZ = 0

        self.calibration_x = 0
        self.calibration_y = 0
        self.calibration_z = 0

        self.gripper_open = True

        self.should_move = False

    def safeBounds(self, Tnew):
        """bounding box for robotic control assuring robot does not collide with table or self"""
        if not hasattr(Tnew, 'translation'):
            print("T type error")
            return False
        if Tnew.translation[1] > -0.3:
            print("value above 0.3 y:", Tnew.translation[1])
            return False
        if Tnew.translation[2] < 0.2:
            print("value below 0.2 z:", Tnew.translation[2])
            return False

        # spherical bound
        if math.sqrt(Tnew.translation[0]**2 + Tnew.translation[1]**2 + Tnew.translation[2]**2) > 0.85:
            return False
        
        return True
    
    def update_net_data(self, Tnew, ignore_bound=False):
        """used to synch destination goal for robot over multiple threads. updates goal position"""
        if ignore_bound or self.safeBounds(Tnew):
            self.net_data.set_updated_value(Tnew)
        else:
            print("out of bounds")
    
    def move_manually(self, T):
        """forced robot movement mostly used for manual calibration"""
        self.T = T
        self.update_net_data(T, True)

    def initRobot(self, ai_thread):
        """robot inishilization for calibrating start position"""
        self.inX = self.T.translation[0]
        self.inY = self.T.translation[1]
        self.inZ = self.T.translation[2]

        self.calibration_x, self.calibration_y, self.calibration_z = ai_thread.getKalmanEstimates()

        print("starting with", self.calibration_x, self.calibration_y, self.calibration_z)

        self.should_move = True

    def move_robot(self, ai_thread):
        """constant robot movement updates with lowpass filter and hand gesture controlls"""
        if not self.should_move:
            return
        
        try:
            # lowpass filter
            avg_x = 0
            avg_y = 0
            avg_z = 0
        
            x, y, z = ai_thread.getKalmanEstimates()
            # x, y, z = ai_thread.get_coordinates()
            x = x - self.calibration_x
            y = y - self.calibration_y
            z = z - self.calibration_z

            x = x * self.reduced_movement
            y = y * self.reduced_movement
            z = z * self.reduced_movement

            #print(f"x={x}, y={y}, z={z}")

            gesture = ai_thread.get_gesture()
            # print(f"x={x}, y={y}, z={z}, gesture={gesture}")
            # time.sleep(0.5)

            if not self.gripper_open and gesture == "Open_Palm":
                self.gripper_open = True
                self.robot.openGripper()
                print(f"detected gesture: {gesture}")
            elif self.gripper_open and gesture == "Closed_Fist":
                self.gripper_open = False
                self.robot.closeGripper()
                print(f"detected gesture: {gesture}")
            elif gesture == "Thumb_Up":
                print(f"detected gesture: {gesture}")
                self.net_data.stop_mover()

                if self.cfg.real:
                    self.robot.stopRobot()

                if self.cfg.visualizer:
                    self.robot.killManipulatorVisualizer()

                if self.cfg.save_log:
                    self.robot._log_manager.saveLog()
                
                ai_thread.stop()

            # lowpass filter
            avg_x = avg_x * (1 - self.alpha) + x * self.alpha
            avg_y = avg_y * (1 - self.alpha) + y * self.alpha
            avg_z = avg_z * (1 - self.alpha) + z * self.alpha

            self.T.translation = np.array([self.inX - avg_x, self.inY - avg_z, self.inZ - avg_y])

            self.update_net_data(self.T)

        except Exception as e:
            print(e)
            print("Stopping...")

            if self.cfg.real:
                self.robot.stopRobot()

            if self.cfg.visualizer:
                self.robot.killManipulatorVisualizer()

            if self.cfg.save_log:
                self.robot._log_manager.saveLog()
            
            ai_thread.stop()
            self.net_data.stop_mover()
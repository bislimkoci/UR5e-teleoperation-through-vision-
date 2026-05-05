import os
print("CWD:", os.getcwd())

import ai_detection_thread as ai
import filter_regulator_controller_thread as fc
import time

#Initialize all classes and start each thread accordingly

if __name__ == "__main__":
    ai_thread = ai.AI_detection_thread("10.8.194.187")
    filter_controller = fc.Filter_regulator_controller_thread(ai_thread)

    ai_thread.start()
    filter_controller.start()

    try:
        # Keep the main thread alive so the interpreter doesn't shut down
        while ai_thread.is_alive():
            time.sleep(1)
    except KeyboardInterrupt:
        print("Shutting down...")
        ai_thread.stop()
        filter_controller.stop()
        ai_thread.join()
        filter_controller.join()
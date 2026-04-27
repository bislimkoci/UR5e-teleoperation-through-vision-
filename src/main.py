import os
print("CWD:", os.getcwd())

import ai_detection_thread as ai
import time

#Initialize all classes and start each thread accordingly

if __name__ == "__main__":

    ai_thread = ai.AI_detection_thread() # ai.AI_detection_thread("ip_address")
    ai_thread.start()

    try:
        while True:
            x, y, z, gesture = ai_thread.get_data()
            print(f"x={x}, y={y}, z={z}, gesture={gesture}")
            time.sleep(0.5)

    except KeyboardInterrupt:
        print("Stopping...")
        ai_thread.stop()
        ai_thread.join()
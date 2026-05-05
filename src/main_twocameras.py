import os
import time

import ai_detection_thread_twocameras as ai
import filter_regulator_controller_thread as fc

print("CWD:", os.getcwd())


if __name__ == "__main__":

    ai_thread = ai.AI_detection_thread_twocameras(
        cam_left=0,      # laptop camera
        cam_right=1,     # external C920
        show_camera=True,
        calibration_file="stereo_calibration.npz"   # 先不做3D标定；之后改成 "stereo_calibration.npz"
    )

    filter_controller = fc.Filter_regulator_controller_thread(ai_thread)

    ai_thread.start()
    filter_controller.start()

    try:
        while ai_thread.is_alive():
            time.sleep(1)

    except KeyboardInterrupt:
        print("Shutting down...")

    finally:
        ai_thread.stop()
        filter_controller.stop()

        ai_thread.join()
        filter_controller.join()

        print("Stopped.")
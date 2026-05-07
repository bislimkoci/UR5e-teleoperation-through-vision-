import cv2

for backend_name, backend in [
    ("DSHOW", cv2.CAP_DSHOW),
    ("MSMF", cv2.CAP_MSMF),
    ("ANY", cv2.CAP_ANY),
]:
    print(f"\nBackend: {backend_name}")

    for i in range(10):
        cap = cv2.VideoCapture(i, backend)

        if cap.isOpened():
            ret, frame = cap.read()
            print(f"Camera {i}:opened, ret={ret}, shape={frame.shape if ret else None}")
            cap.release()
        else:
            print(f"Camera {i}: not available")


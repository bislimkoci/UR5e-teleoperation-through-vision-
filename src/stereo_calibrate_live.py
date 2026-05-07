import cv2
import numpy as np
import time

# set camera properties for image capture
def configure_camera(cap):
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # video codec - Motion JPEG format
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)  # resolution - 640*480
    cap.set(cv2.CAP_PROP_FPS, 30)  # frame rate - 30r/s

# capture frames from both cameras simultaneously
def read_stereo(cap_left, cap_right):
    ok_l = cap_left.grab()
    ok_r = cap_right.grab() # grab() can catch frames without decoding

    # before decoding ensure we catch frames from both cameras at nearly same time
    if not ok_l or not ok_r:
        return False, None, None

    # decode the captured frames
    ok_l, frame_l = cap_left.retrieve()
    ok_r, frame_r = cap_right.retrieve()

    if not ok_l or not ok_r:
        return False, None, None

    return True, frame_l, frame_r


def main():
    # cheeseboard parameters
    pattern_size = (7, 7)  # inner corners not the number of grids
    square_size = 0.025  # not accurate, change data based on the specific general cheeseboard from opencv
    target_pairs = 10  # the number of calibration pairs

    # create 3D coordinates of chessboard corners in real world space
    objp = np.zeros((pattern_size[0] * pattern_size[1], 3), np.float32)
    objp[:, :2] = np.mgrid[
        0:pattern_size[0],
        0:pattern_size[1]
    ].T.reshape(-1, 2)
    objp *= square_size

    objpoints = []  # list storing 3D chessboard points
    imgpoints_left = []
    imgpoints_right = []

    # camera initialization
    # use DirectShow backend to force open webcam which is older
    cap_left = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap_right = cv2.VideoCapture(4, cv2.CAP_V4L2)
    # cap_left = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    # cap_right = cv2.VideoCapture(1, cv2.CAP_DSHOW)

    configure_camera(cap_left)
    configure_camera(cap_right)

    time.sleep(1)

    if not cap_left.isOpened():
        raise RuntimeError("Cannot open left camera")

    if not cap_right.isOpened():
        raise RuntimeError("Cannot open right camera")


    # Sub-Pixel Refinement
    # defines when to stop the iterative algorithms
    # max iterations = 30; accuracy threshold = 0.001
    criteria =(
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001
    )

    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE

    image_size = None

    print("Move the chessboard to different positions.")
    print("Press 's' to save a valid pair.")
    print("Press ESC to quit.")

    # Main calibration loop
    # keep capturing data until we have enough valid pairs
    while len(objpoints) < target_pairs:
        ok, frame_l, frame_r = read_stereo(cap_left, cap_right)

        if not ok:
            continue

        gray_l = cv2.cvtColor(frame_l, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(frame_r, cv2.COLOR_BGR2GRAY)

        image_size = gray_l.shape[::-1]

        # chessboard  corners detection
        # find chessboard corners in both images
        found_l, corners_l = cv2.findChessboardCornersSB(
            gray_l,
            pattern_size,
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )

        found_r, corners_r = cv2.findChessboardCornersSB(
            gray_r,
            pattern_size,
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )

        # display corners detected
        display_l = frame_l.copy()
        display_r = frame_r.copy()

        if found_l:
             cv2.drawChessboardCorners(display_l, pattern_size, corners_l, found_l)
            # for corner in corners_l:
            #     x, y = int(corner[0][0]), int(corner[0][1])
            #     cv2.circle(display_l, (x, y), 4, (0, 255, 0), -1)

        if found_r:
             cv2.drawChessboardCorners(display_r, pattern_size, corners_r, found_r)
            # for corner in corners_r:
            #     x, y = int(corner[0][0]), int(corner[0][1])
            #     cv2.circle(display_r, (x, y), 4, (0, 255, 0), -1)

        cv2.putText(
            display_l,
            f"Pairs: {len(objpoints)}/{target_pairs}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2
        )

        cv2.imshow("Left calibration", display_l)
        cv2.imshow("Right calibration", display_r)

        # set keyboard: press s to save a valid calibration pair
        key = cv2.waitKey(1) & 0xFF

        if key == ord("s"):
            if found_l and found_r:
                corners_l = cv2.cornerSubPix(
                    gray_l,
                    corners_l,
                    (11, 11),
                    (-1, -1),
                    criteria
                )

                corners_r = cv2.cornerSubPix(
                    gray_r,
                    corners_r,
                    (11, 11),
                    (-1, -1),
                    criteria
                )

                objpoints.append(objp)
                imgpoints_left.append(corners_l)
                imgpoints_right.append(corners_r)

                print(f"Saved valid pair {len(objpoints)}/{target_pairs}")

            else:
                print("Chessboard not found in both cameras. Pair not saved.")

        elif key == 27:
            break

    cap_left.release()
    cap_right.release()
    cv2.destroyAllWindows()

    if len(objpoints) < target_pairs:
        raise RuntimeError("Too few valid calibration pairs.")

    print("Calibrating left camera...")

    # Camera calibration
    '''
    
    K1/K2: Camera intrinsic matrix (focal length, principal point, skew)
    dist1 / dist2: Distortion coefficients(radial and tangential)
    ret_l/ret_r: Reprojection error
    
    '''
    ret_l, K1, dist1, _, _ = cv2.calibrateCamera(
        objpoints,
        imgpoints_left,
        image_size,
        None,
        None
    )

    print("Calibrating right camera...")
    ret_r, K2, dist2, _, _ = cv2.calibrateCamera(
        objpoints,
        imgpoints_right,
        image_size,
        None,
        None
    )

    # Stereo Calibration
    '''
    
    Computes stereo parameters:
    R: Rotation matrix 
    T: Translation vector
    E: geometry relationship
    F: Fundamental matrix
    
    '''
    print("Stereo calibration...")
    ret_s, K1, dist1, K2, dist2, R, T, E, F = cv2.stereoCalibrate(
        objpoints,
        imgpoints_left,
        imgpoints_right,
        K1,
        dist1,
        K2,
        dist2,
        image_size,
        flags=cv2.CALIB_FIX_INTRINSIC
    )

    print("Stereo rectification...")
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(
        K1,
        dist1,
        K2,
        dist2,
        image_size,
        R,
        T,
        flags=cv2.CALIB_ZERO_DISPARITY,
        alpha=0
    )

    np.savez(
        "stereo_calibration.npz",
        K1=K1,
        dist1=dist1,
        K2=K2,
        dist2=dist2,
        R=R,
        T=T,
        E=E,
        F=F,
        R1=R1,
        R2=R2,
        P1=P1,
        P2=P2,
        Q=Q,
        image_size=image_size
    )

    print("Saved stereo_calibration.npz")
    print("Left reprojection error:", ret_l)
    print("Right reprojection error:", ret_r)
    print("Stereo reprojection error:", ret_s)


if __name__ == "__main__":
    main()
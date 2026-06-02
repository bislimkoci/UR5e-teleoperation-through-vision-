# UR5e Teleoperation Using Hand Tracking

![Project Demo](report/IMG_9679.jpg)
![Project Demo](report/IMG_9682.jpg)


## Project Overview

This project enables teleoperation of a **UR5e robotic arm** using real-time hand tracking. The system uses **MediaPipe** and a stereo camera setup consisting of two closely positioned cameras to estimate hand movements in 3D space. These movements are then translated into robot commands, allowing a user to control the robot arm naturally with their hand.

The project includes:

* Real-time hand tracking using MediaPipe
* Stereo camera calibration and coordinate estimation
* Kalman filtering for smoother tracking
* Communication with a UR5e robot
* Support for an OnRobot gripper

---

## System Requirements

### Hardware

* UR5e Robot Arm
* Two USB Cameras
* Computer running Linux
* Network connection to the robot
* Chessboard

### Software

* Python 3.8+
* OpenCV
* MediaPipe
* NumPy
* Simple Manipulator Control Library

---

## Installation

### 1. Clone the Repository

```bash
git clone <repository-url>
cd <project-folder>
```


### 2. Create a Python Virtual Environment
```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install Dependencies

Install the required Python packages:

```bash
pip install opencv-python
pip install mediapipe
pip install numpy
```

Install the **Simple Manipulator Control** library according to its installation instructions, and download the dependencies needed for this software.

---

## 4. Camera Calibration

Before teleoperation can be started, the stereo camera system and Kalman filter must be calibrated.

Run:

```bash
python3 src/sample_coords.py
```

The calibration process will collect sample coordinates and generate a calibration file (`.npz`).

Use the chessboard and put align the chessboards so that it collects 9 sample points, from top left to bottom right.

---

## 5. Running the Teleoperation System

After calibration has finished, start the teleoperation program:

```bash
python3 teleoperate.py --real --robot_ip 192.168.1.150 --no-plotter --gripper=onrobot
```

### Startup Procedure

1. The program will connect to the robot.
2. You will be asked to center the robot.
3. Use the following keys to move the robot:

| Key | Direction |
| --- | --------- |
| W   | Forward   |
| S   | Backward  |
| A   | Left      |
| D   | Right     |
| Q   | Up        |
| E   | Down      |

4. Press **Enter** when the robot is centered.
5. Place your hand in the center of the cameras' field of view.
6. Press **Enter** again.
7. The robot will begin following your hand movements.



---



## Authors

* Jinxiao Wan
* Linnéa Westlin
* Sahand Hesar
* Bislim Koci
* Axel Lundquist



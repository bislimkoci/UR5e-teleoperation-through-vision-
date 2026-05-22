import numpy as np
from filterpy.kalman import KalmanFilter

class DualKalmanTracker:
    """
    Encapsulates both a custom Kalman filter and a filterpy implementation 
    for smoothing 3D coordinates.
    """
    def __init__(self, matrix_file="Covariance_matrix_R2.npz"):
        # Load pre-calculated Kalman matrices
        kalman_data = np.load(matrix_file)
        self.R2_kalman = kalman_data["R2"]
        self.L = kalman_data["L"]
        self.P = kalman_data["P"]
        self.Phi = kalman_data["Phi"]
        self.C = kalman_data["C"]
        self.GRG = kalman_data["GRG"]

        # Custom Kalman State
        self.coords_filt_k = np.zeros(6)
        self.coords_pred_k_1 = np.zeros(6)
        self.first_iteration = True

        # FilterPy Kalman Setup
        self.kf = KalmanFilter(dim_x=6, dim_z=3)
        self.kf.F = self.Phi           # State transition matrix
        self.kf.B = None               # Control input matrix
        self.kf.H = self.C             # Measurement function
        self.kf.Q = self.GRG           # Process noise covariance
        self.kf.R = self.R2_kalman     # Measurement noise covariance
        self.kf.x = np.zeros((6, 1))   # Initial state estimate
        self.kf.P = 1000 * np.eye(6)   # Initial covariance matrix (high uncertainty)

    def update(self, x: float, y: float, z: float):
        """Updates both filters with a new physical measurement."""
        meas_z = np.array([x, y, z])

        # Custom Kalman Update
        if self.first_iteration:
            self.coords_filt_k = np.array([x, y, z, 0, 0, 0])
            self.coords_pred_k_1 = self.Phi @ self.coords_filt_k
            
            # FilterPy initialization
            self.kf.x = meas_z.reshape(3, 1)
            self.first_iteration = False
            return

        # Custom Kalman Math
        coords_pred_k_1_temp = self.coords_pred_k_1.copy()
        self.coords_filt_k = coords_pred_k_1_temp + self.L @ (meas_z - self.C @ coords_pred_k_1_temp)
        self.coords_pred_k_1 = self.Phi @ self.coords_filt_k

        # FilterPy Math
        self.kf.predict()
        self.kf.update(meas_z)

    def predict_only(self):
        """Advances the state without a measurement (used when hands are lost)."""
        if not self.first_iteration:
            # Custom filter simply shifts prediction to current
            self.coords_filt_k = self.coords_pred_k_1.copy()
            self.coords_pred_k_1 = self.Phi @ self.coords_filt_k
            
            # Filterpy prediction step without a measurement update
            self.kf.predict()

    def get_custom_estimate(self):
        """Returns the smoothed (x, y, z) output from the custom Kalman filter."""
        return tuple(self.coords_filt_k[:3])

    def get_filterpy_estimate(self):
        """Returns the smoothed (x, y, z) output from the filterpy Kalman filter."""
        return tuple(self.kf.x[:3, 0])
        
    def get_prediction(self):
        """Returns the predicted next step (useful for filling in missing frames)."""
        return tuple(self.coords_pred_k_1[:3])
"""
Extended Kalman Filter for Multi-Sensor Fusion
Combines GNSS, INS, UWB, and WiFi measurements
"""

import numpy as np

class EKFusion:
    """
    Extended Kalman Filter for PNT sensor fusion
    
    State vector: [px, py, pz, vx, vy, vz, bax, bay, baz]
    - Position (3)
    - Velocity (3)  
    - Accelerometer bias (3)
    """
    
    def __init__(self, dt=0.1):
        """
        Initialize EKF
        
        Parameters:
        -----------
        dt : float
            Time step (seconds)
        """
        self.dt = dt
        self.n_states = 9
        
        # State vector
        self.x = np.zeros(self.n_states)
        
        # State covariance
        self.P = np.eye(self.n_states) * 100
        
        # Process noise covariance
        self.Q = np.diag([
            0.1, 0.1, 0.1,      # Position process noise
            0.01, 0.01, 0.01,   # Velocity process noise
            0.001, 0.001, 0.001  # Bias process noise
        ])
        
        # Measurement noise covariances (default values)
        self.R_gnss = np.eye(3) * 25      # GNSS (5m std)
        self.R_uwb = np.eye(3) * 0.25     # UWB (0.5m std)
        self.R_wifi = np.eye(3) * 100     # WiFi (10m std)
        
    def reset(self, position, velocity=None):
        """Reset filter state"""
        self.x[:3] = position
        if velocity is not None:
            self.x[3:6] = velocity
        else:
            self.x[3:6] = 0
        self.x[6:9] = 0  # Bias
        self.P = np.eye(self.n_states) * 100
        
    def predict(self, acceleration=None):
        """
        EKF prediction step
        
        Parameters:
        -----------
        acceleration : array-like, optional
            Measured acceleration [ax, ay, az]
        """
        dt = self.dt
        
        # State transition matrix
        F = np.eye(self.n_states)
        F[0, 3] = dt  # px += vx * dt
        F[1, 4] = dt  # py += vy * dt
        F[2, 5] = dt  # pz += vz * dt
        
        # If we have acceleration measurement
        if acceleration is not None:
            # Correct for bias
            acc_corrected = np.array(acceleration) - self.x[6:9]
            
            # Update velocity with acceleration
            self.x[3:6] += acc_corrected * dt
            
            # Control input matrix
            B = np.zeros((self.n_states, 3))
            B[3:6, :] = np.eye(3) * dt
            
        # Predict state
        self.x = F @ self.x
        
        # Predict covariance
        self.P = F @ self.P @ F.T + self.Q
        
    def update_gnss(self, measurement, dop=2.0):
        """
        Update with GNSS measurement
        
        Parameters:
        -----------
        measurement : array-like
            GNSS position measurement [x, y, z]
        dop : float
            Dilution of Precision
        """
        # Measurement matrix (observe position)
        H = np.zeros((3, self.n_states))
        H[:3, :3] = np.eye(3)
        
        # Scale R by DOP
        R = self.R_gnss * (dop ** 2)
        
        self._kalman_update(measurement, H, R)
        
    def update_uwb(self, measurement):
        """
        Update with UWB measurement
        
        Parameters:
        -----------
        measurement : array-like
            UWB position measurement [x, y, z]
        """
        H = np.zeros((3, self.n_states))
        H[:3, :3] = np.eye(3)
        
        self._kalman_update(measurement, H, self.R_uwb)
        
    def update_wifi(self, measurement):
        """
        Update with WiFi measurement
        
        Parameters:
        -----------
        measurement : array-like
            WiFi position measurement [x, y, z]
        """
        H = np.zeros((3, self.n_states))
        H[:3, :3] = np.eye(3)
        
        self._kalman_update(measurement, H, self.R_wifi)
        
    def _kalman_update(self, z, H, R):
        """
        Generic Kalman filter update
        
        Parameters:
        -----------
        z : array-like
            Measurement vector
        H : array-like
            Measurement matrix
        R : array-like
            Measurement noise covariance
        """
        z = np.array(z)
        
        # Innovation
        y = z - H @ self.x
        
        # Innovation covariance
        S = H @ self.P @ H.T + R
        
        # Kalman gain
        K = self.P @ H.T @ np.linalg.inv(S)
        
        # State update
        self.x = self.x + K @ y
        
        # Covariance update (Joseph form for numerical stability)
        I_KH = np.eye(self.n_states) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        
    def get_position(self):
        """Get current position estimate"""
        return self.x[:3].copy()
    
    def get_velocity(self):
        """Get current velocity estimate"""
        return self.x[3:6].copy()
    
    def get_covariance(self):
        """Get position covariance (3x3)"""
        return self.P[:3, :3].copy()
    
    def get_position_uncertainty(self):
        """Get 1-sigma position uncertainty"""
        return np.sqrt(np.diag(self.P[:3, :3]))

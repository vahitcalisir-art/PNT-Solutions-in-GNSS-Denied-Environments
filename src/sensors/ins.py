"""
INS (Inertial Navigation System) Model
Simulates IMU measurements and strapdown navigation
"""

import numpy as np

class INS:
    """
    Inertial Navigation System sensor model
    
    Simulates MEMS IMU with:
    - Accelerometer bias and noise
    - Gyroscope bias and noise
    - Strapdown navigation equations
    """
    
    def __init__(self, acc_bias=0.001, acc_noise=0.0001, 
                 gyro_bias=0.01, gyro_noise=0.001):
        """
        Initialize INS sensor
        
        Parameters:
        -----------
        acc_bias : float
            Accelerometer bias (g)
        acc_noise : float
            Accelerometer noise density (g/sqrt(Hz))
        gyro_bias : float
            Gyroscope bias (deg/hr)
        gyro_noise : float
            Gyroscope noise density (deg/hr/sqrt(Hz))
        """
        self.acc_bias = acc_bias * 9.81  # Convert to m/s^2
        self.acc_noise = acc_noise * 9.81
        self.gyro_bias = np.radians(gyro_bias / 3600)  # Convert to rad/s
        self.gyro_noise = np.radians(gyro_noise / 3600)
        
        # State variables
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.attitude = np.eye(3)  # DCM
        
        # Bias estimates (random walk)
        self.current_acc_bias = np.random.normal(0, self.acc_bias, 3)
        self.current_gyro_bias = np.random.normal(0, self.gyro_bias, 3)
        
    def reset(self, position, velocity):
        """Reset INS state"""
        self.position = np.array(position)
        self.velocity = np.array(velocity)
        self.attitude = np.eye(3)
        
    def update(self, true_acceleration, true_angular_rate, dt):
        """
        Update INS state with new IMU measurements
        
        Parameters:
        -----------
        true_acceleration : array-like
            True specific force [ax, ay, az] (m/s^2)
        true_angular_rate : array-like
            True angular rate [wx, wy, wz] (rad/s)
        dt : float
            Time step (seconds)
            
        Returns:
        --------
        tuple : (position, velocity)
        """
        # Simulate IMU measurements with errors
        acc_meas = np.array(true_acceleration) + self.current_acc_bias + \
                   np.random.normal(0, self.acc_noise, 3)
        gyro_meas = np.array(true_angular_rate) + self.current_gyro_bias + \
                    np.random.normal(0, self.gyro_noise, 3)
        
        # Bias random walk
        self.current_acc_bias += np.random.normal(0, self.acc_bias * 0.01, 3) * dt
        self.current_gyro_bias += np.random.normal(0, self.gyro_bias * 0.01, 3) * dt
        
        # Update attitude using gyro measurements
        omega_skew = np.array([
            [0, -gyro_meas[2], gyro_meas[1]],
            [gyro_meas[2], 0, -gyro_meas[0]],
            [-gyro_meas[1], gyro_meas[0], 0]
        ])
        self.attitude = self.attitude @ (np.eye(3) + omega_skew * dt)
        
        # Orthonormalize attitude matrix
        U, _, Vt = np.linalg.svd(self.attitude)
        self.attitude = U @ Vt
        
        # Transform acceleration to navigation frame
        acc_nav = self.attitude @ acc_meas
        
        # Add gravity (assuming flat Earth)
        gravity = np.array([0, 0, -9.81])
        acc_nav = acc_nav + gravity
        
        # Update velocity and position
        self.velocity += acc_nav * dt
        self.position += self.velocity * dt + 0.5 * acc_nav * dt**2
        
        return self.position.copy(), self.velocity.copy()
    
    def get_position(self):
        """Get current INS position estimate"""
        return self.position.copy()
    
    def get_velocity(self):
        """Get current INS velocity estimate"""
        return self.velocity.copy()

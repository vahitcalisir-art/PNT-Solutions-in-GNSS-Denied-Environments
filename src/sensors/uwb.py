"""
UWB (Ultra-Wideband) Positioning Model
Simulates UWB two-way ranging and positioning
"""

import numpy as np

class UWB:
    """
    Ultra-Wideband positioning system model
    
    Simulates:
    - Two-Way Ranging (TWR)
    - Multilateration positioning
    - NLOS detection and mitigation
    """
    
    def __init__(self, num_anchors=6, noise_std=0.1, nlos_prob=0.2, nlos_bias=0.5):
        """
        Initialize UWB system
        
        Parameters:
        -----------
        num_anchors : int
            Number of UWB anchors
        noise_std : float
            Ranging noise standard deviation (meters)
        nlos_prob : float
            Probability of NLOS condition
        nlos_bias : float
            NLOS positive bias (meters)
        """
        self.num_anchors = num_anchors
        self.noise_std = noise_std
        self.nlos_prob = nlos_prob
        self.nlos_bias = nlos_bias
        
        # Generate anchor positions (distributed around area)
        self.anchor_positions = self._generate_anchor_positions()
        
    def _generate_anchor_positions(self):
        """Generate anchor positions in a distributed pattern"""
        anchors = []
        
        # Place anchors at corners and mid-points of a cube
        if self.num_anchors >= 4:
            # Corner anchors
            anchors.append([0, 0, 0])
            anchors.append([50, 0, 0])
            anchors.append([0, 50, 0])
            anchors.append([50, 50, 0])
            
        if self.num_anchors >= 6:
            # Mid-height anchors
            anchors.append([25, 0, 15])
            anchors.append([25, 50, 15])
            
        if self.num_anchors >= 8:
            # Top anchors
            anchors.append([0, 25, 25])
            anchors.append([50, 25, 25])
            
        return np.array(anchors[:self.num_anchors])
    
    def set_anchor_positions(self, positions):
        """Set custom anchor positions"""
        self.anchor_positions = np.array(positions)
        self.num_anchors = len(positions)
        
    def get_ranges(self, true_position):
        """
        Get range measurements to all anchors
        
        Parameters:
        -----------
        true_position : array-like
            True position [x, y, z]
            
        Returns:
        --------
        tuple : (ranges, anchor_positions, valid_flags)
        """
        true_position = np.array(true_position)
        ranges = []
        valid = []
        
        for anchor_pos in self.anchor_positions:
            # True range
            true_range = np.linalg.norm(true_position - anchor_pos)
            
            # Add measurement noise
            noise = np.random.normal(0, self.noise_std)
            
            # NLOS detection (random)
            if np.random.random() < self.nlos_prob:
                # NLOS condition - add positive bias
                nlos_error = np.abs(np.random.normal(self.nlos_bias, self.nlos_bias/2))
                measured_range = true_range + noise + nlos_error
                valid.append(False)  # Mark as potentially NLOS
            else:
                measured_range = true_range + noise
                valid.append(True)
                
            ranges.append(max(0, measured_range))  # Range must be positive
            
        return np.array(ranges), self.anchor_positions, np.array(valid)
    
    def get_position(self, true_position):
        """
        Estimate position using multilateration
        
        Parameters:
        -----------
        true_position : array-like
            True position (for range simulation)
            
        Returns:
        --------
        tuple : (estimated_position, accuracy_estimate)
        """
        ranges, anchors, valid = self.get_ranges(true_position)
        
        # Use Gauss-Newton multilateration
        # Initial guess at centroid of anchors
        x = np.mean(anchors, axis=0)
        
        for iteration in range(10):
            # Compute residuals
            residuals = []
            jacobian = []
            
            for i, (anchor, range_meas) in enumerate(zip(anchors, ranges)):
                predicted_range = np.linalg.norm(x - anchor)
                residuals.append(range_meas - predicted_range)
                
                # Jacobian row
                if predicted_range > 0.01:
                    jac_row = (x - anchor) / predicted_range
                else:
                    jac_row = np.zeros(3)
                jacobian.append(jac_row)
                
            residuals = np.array(residuals)
            jacobian = np.array(jacobian)
            
            # Weighted least squares update
            weights = np.diag(valid.astype(float) * 0.5 + 0.5)  # Lower weight for NLOS
            
            try:
                JtWJ = jacobian.T @ weights @ jacobian
                JtWr = jacobian.T @ weights @ residuals
                delta = np.linalg.solve(JtWJ + 0.01*np.eye(3), JtWr)
                x = x + delta
                
                if np.linalg.norm(delta) < 0.001:
                    break
            except:
                break
                
        # Estimate accuracy from residuals
        final_residuals = []
        for anchor, range_meas in zip(anchors, ranges):
            pred = np.linalg.norm(x - anchor)
            final_residuals.append(range_meas - pred)
        accuracy_estimate = np.std(final_residuals)
        
        return x, accuracy_estimate

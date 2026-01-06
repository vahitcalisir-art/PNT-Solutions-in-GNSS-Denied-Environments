"""
WiFi RSSI-based Positioning Model
Simulates WiFi fingerprinting and trilateration
"""

import numpy as np

class WiFi:
    """
    WiFi RSSI-based positioning system model
    
    Simulates:
    - Log-distance path loss
    - Shadow fading
    - RSSI-based trilateration
    """
    
    def __init__(self, num_aps=5, tx_power=-40, path_loss_exp=2.5, 
                 shadow_std=4.0, reference_dist=1.0):
        """
        Initialize WiFi positioning system
        
        Parameters:
        -----------
        num_aps : int
            Number of WiFi access points
        tx_power : float
            Transmit power at reference distance (dBm)
        path_loss_exp : float
            Path loss exponent (2.0 for free space, 2.5-4.0 indoor)
        shadow_std : float
            Shadow fading standard deviation (dB)
        reference_dist : float
            Reference distance for path loss model (meters)
        """
        self.num_aps = num_aps
        self.tx_power = tx_power
        self.path_loss_exp = path_loss_exp
        self.shadow_std = shadow_std
        self.reference_dist = reference_dist
        
        # Generate AP positions
        self.ap_positions = self._generate_ap_positions()
        
    def _generate_ap_positions(self):
        """Generate access point positions"""
        aps = []
        
        # Distribute APs around the area
        for i in range(self.num_aps):
            angle = 2 * np.pi * i / self.num_aps
            radius = 30 + np.random.uniform(-5, 5)
            x = 25 + radius * np.cos(angle)
            y = 25 + radius * np.sin(angle)
            z = np.random.uniform(2, 4)  # Ceiling mounted
            aps.append([x, y, z])
            
        return np.array(aps)
    
    def set_ap_positions(self, positions):
        """Set custom AP positions"""
        self.ap_positions = np.array(positions)
        self.num_aps = len(positions)
        
    def get_rssi(self, true_position):
        """
        Get RSSI measurements from all APs
        
        Parameters:
        -----------
        true_position : array-like
            True position [x, y, z]
            
        Returns:
        --------
        tuple : (rssi_values, ap_positions)
        """
        true_position = np.array(true_position)
        rssi_values = []
        
        for ap_pos in self.ap_positions:
            # Compute distance
            distance = np.linalg.norm(true_position - ap_pos)
            distance = max(distance, self.reference_dist)  # Minimum distance
            
            # Log-distance path loss model
            path_loss = 10 * self.path_loss_exp * np.log10(distance / self.reference_dist)
            
            # Add shadow fading
            shadow_fading = np.random.normal(0, self.shadow_std)
            
            # Compute RSSI
            rssi = self.tx_power - path_loss + shadow_fading
            rssi_values.append(rssi)
            
        return np.array(rssi_values), self.ap_positions
    
    def rssi_to_distance(self, rssi):
        """
        Convert RSSI to estimated distance
        
        Parameters:
        -----------
        rssi : float
            Received signal strength (dBm)
            
        Returns:
        --------
        float : Estimated distance (meters)
        """
        distance = self.reference_dist * 10 ** ((self.tx_power - rssi) / 
                                                 (10 * self.path_loss_exp))
        return distance
    
    def get_position(self, true_position):
        """
        Estimate position using weighted trilateration
        
        Parameters:
        -----------
        true_position : array-like
            True position (for RSSI simulation)
            
        Returns:
        --------
        tuple : (estimated_position, accuracy_estimate)
        """
        rssi_values, ap_positions = self.get_rssi(true_position)
        
        # Convert RSSI to distances
        distances = np.array([self.rssi_to_distance(rssi) for rssi in rssi_values])
        
        # Weights based on RSSI (stronger signal = more reliable)
        weights = 10 ** (rssi_values / 20)  # Linear scale from dB
        weights = weights / np.sum(weights)
        
        # Weighted least squares trilateration
        # Initial guess
        x = np.average(ap_positions, axis=0, weights=weights)
        
        for iteration in range(20):
            residuals = []
            jacobian = []
            
            for ap_pos, dist in zip(ap_positions, distances):
                predicted_dist = np.linalg.norm(x - ap_pos)
                residuals.append(dist - predicted_dist)
                
                if predicted_dist > 0.1:
                    jac_row = (x - ap_pos) / predicted_dist
                else:
                    jac_row = np.zeros(3)
                jacobian.append(jac_row)
                
            residuals = np.array(residuals)
            jacobian = np.array(jacobian)
            W = np.diag(weights)
            
            try:
                JtWJ = jacobian.T @ W @ jacobian
                JtWr = jacobian.T @ W @ residuals
                delta = np.linalg.solve(JtWJ + 0.1*np.eye(3), JtWr)
                x = x + delta
                
                if np.linalg.norm(delta) < 0.01:
                    break
            except:
                break
                
        # Estimate accuracy
        accuracy_estimate = np.std(residuals) * 2  # Rough estimate
        
        return x, accuracy_estimate

"""
GNSS Spoofing and Jamming Detection
Position-level and signal-level integrity monitoring
"""

import numpy as np
from collections import deque

class SpoofingDetector:
    """
    Spoofing and jamming detection system
    
    Implements:
    - Position jump detection
    - DOP anomaly detection
    - Cross-validation with alternative sources
    - Integrity scoring
    """
    
    def __init__(self, max_velocity=50.0, history_size=10):
        """
        Initialize detector
        
        Parameters:
        -----------
        max_velocity : float
            Maximum plausible velocity (m/s)
        history_size : int
            Number of samples to keep in history
        """
        self.max_velocity = max_velocity
        self.history_size = history_size
        
        # Position history
        self.position_history = deque(maxlen=history_size)
        self.dop_history = deque(maxlen=history_size)
        self.time_history = deque(maxlen=history_size)
        
        # Alert states
        self.spoofing_alert = False
        self.jamming_alert = False
        self.integrity_score = 1.0
        
        # Thresholds
        self.dop_change_threshold = 5.0
        self.min_dop_threshold = 1.0  # Suspiciously good
        self.max_dop_threshold = 20.0  # Degraded
        
    def update(self, gnss_position, dop, timestamp, alt_position=None):
        """
        Update detector with new measurements
        
        Parameters:
        -----------
        gnss_position : array-like
            GNSS position measurement [x, y, z]
        dop : float
            Dilution of Precision
        timestamp : float
            Measurement timestamp
        alt_position : array-like, optional
            Alternative position (e.g., from UWB)
            
        Returns:
        --------
        dict : Detection results and integrity score
        """
        gnss_position = np.array(gnss_position)
        
        alerts = {
            'position_jump': False,
            'dop_anomaly': False,
            'cross_validation_fail': False,
            'spoofing_detected': False,
            'jamming_detected': False
        }
        
        # Check position jump
        if len(self.position_history) > 0:
            last_pos = self.position_history[-1]
            last_time = self.time_history[-1]
            dt = timestamp - last_time
            
            if dt > 0:
                implied_velocity = np.linalg.norm(gnss_position - last_pos) / dt
                
                if implied_velocity > self.max_velocity:
                    alerts['position_jump'] = True
                    alerts['spoofing_detected'] = True
                    
        # Check DOP anomaly
        if len(self.dop_history) > 0:
            last_dop = self.dop_history[-1]
            
            # Sudden DOP change
            if abs(dop - last_dop) > self.dop_change_threshold:
                alerts['dop_anomaly'] = True
                
            # Suspiciously good DOP (possible spoofing)
            if dop < self.min_dop_threshold:
                alerts['dop_anomaly'] = True
                alerts['spoofing_detected'] = True
                
            # Very bad DOP (possible jamming)
            if dop > self.max_dop_threshold:
                alerts['dop_anomaly'] = True
                alerts['jamming_detected'] = True
                
        # Cross-validation with alternative source
        if alt_position is not None:
            alt_position = np.array(alt_position)
            position_diff = np.linalg.norm(gnss_position - alt_position)
            
            # If difference is too large, flag potential spoofing
            expected_diff = 10.0  # Expected max difference in normal conditions
            if position_diff > expected_diff * 3:
                alerts['cross_validation_fail'] = True
                alerts['spoofing_detected'] = True
                
        # Update history
        self.position_history.append(gnss_position.copy())
        self.dop_history.append(dop)
        self.time_history.append(timestamp)
        
        # Update alert states
        self.spoofing_alert = alerts['spoofing_detected']
        self.jamming_alert = alerts['jamming_detected']
        
        # Compute integrity score
        self.integrity_score = self._compute_integrity_score(alerts, dop)
        
        return {
            'alerts': alerts,
            'integrity_score': self.integrity_score,
            'spoofing_alert': self.spoofing_alert,
            'jamming_alert': self.jamming_alert
        }
        
    def _compute_integrity_score(self, alerts, dop):
        """
        Compute integrity score based on alerts and DOP
        
        Returns:
        --------
        float : Integrity score [0, 1]
        """
        score = 1.0
        
        # Penalize for alerts
        if alerts['position_jump']:
            score *= 0.3
        if alerts['dop_anomaly']:
            score *= 0.7
        if alerts['cross_validation_fail']:
            score *= 0.4
        if alerts['spoofing_detected']:
            score *= 0.5
        if alerts['jamming_detected']:
            score *= 0.6
            
        # DOP-based penalty
        if dop > 6:
            score *= (6 / dop)
            
        # Stability factor from history
        if len(self.dop_history) >= 3:
            dop_std = np.std(list(self.dop_history)[-3:])
            stability = 1.0 / (1.0 + dop_std)
            score = 0.6 * score + 0.4 * stability
            
        return max(0, min(1, score))
    
    def reset(self):
        """Reset detector state"""
        self.position_history.clear()
        self.dop_history.clear()
        self.time_history.clear()
        self.spoofing_alert = False
        self.jamming_alert = False
        self.integrity_score = 1.0
        
    def get_status(self):
        """Get current detector status"""
        return {
            'spoofing_alert': self.spoofing_alert,
            'jamming_alert': self.jamming_alert,
            'integrity_score': self.integrity_score,
            'samples_in_history': len(self.position_history)
        }

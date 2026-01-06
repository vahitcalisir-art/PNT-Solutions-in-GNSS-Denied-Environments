"""
GNSS Sensor Model
Simulates GPS/GNSS measurements with realistic error sources
"""

import numpy as np

class GNSS:
    """
    Global Navigation Satellite System sensor model
    
    Simulates pseudorange measurements with:
    - Ionospheric delay
    - Tropospheric delay  
    - Multipath effects
    - Receiver noise
    - DOP-based accuracy degradation
    """
    
    def __init__(self, noise_std=5.0, iono_std=5.0, tropo_std=2.0, 
                 multipath_std=2.0, num_satellites=8):
        """
        Initialize GNSS sensor
        
        Parameters:
        -----------
        noise_std : float
            Receiver noise standard deviation (meters)
        iono_std : float
            Ionospheric delay standard deviation (meters)
        tropo_std : float
            Tropospheric delay standard deviation (meters)
        multipath_std : float
            Multipath error standard deviation (meters)
        num_satellites : int
            Number of visible satellites
        """
        self.noise_std = noise_std
        self.iono_std = iono_std
        self.tropo_std = tropo_std
        self.multipath_std = multipath_std
        self.num_satellites = num_satellites
        
        # Generate satellite geometry
        self.satellite_positions = self._generate_satellite_geometry()
        
    def _generate_satellite_geometry(self):
        """Generate satellite positions in ECEF coordinates"""
        orbital_radius = 26559.7e3  # GPS orbital radius in meters
        satellites = []
        
        for i in range(self.num_satellites):
            # Distribute satellites around orbit
            angle = 2 * np.pi * i / self.num_satellites
            elevation = np.random.uniform(15, 75) * np.pi / 180
            
            x = orbital_radius * np.cos(angle) * np.cos(elevation)
            y = orbital_radius * np.sin(angle) * np.cos(elevation)
            z = orbital_radius * np.sin(elevation)
            
            satellites.append([x, y, z])
            
        return np.array(satellites)
    
    def compute_dop(self, receiver_position):
        """
        Compute Dilution of Precision
        
        Parameters:
        -----------
        receiver_position : array-like
            Receiver position [x, y, z]
            
        Returns:
        --------
        dict : DOP values (GDOP, PDOP, HDOP, VDOP)
        """
        H = []
        for sat_pos in self.satellite_positions:
            range_vec = sat_pos - receiver_position
            range_mag = np.linalg.norm(range_vec)
            
            # Unit vector to satellite
            u = range_vec / range_mag
            H.append([-u[0], -u[1], -u[2], 1])
            
        H = np.array(H)
        
        try:
            Q = np.linalg.inv(H.T @ H)
            
            gdop = np.sqrt(np.trace(Q))
            pdop = np.sqrt(Q[0,0] + Q[1,1] + Q[2,2])
            hdop = np.sqrt(Q[0,0] + Q[1,1])
            vdop = np.sqrt(Q[2,2])
            
            return {'GDOP': gdop, 'PDOP': pdop, 'HDOP': hdop, 'VDOP': vdop}
        except:
            return {'GDOP': 99, 'PDOP': 99, 'HDOP': 99, 'VDOP': 99}
    
    def get_measurement(self, true_position, scenario='normal'):
        """
        Generate GNSS position measurement
        
        Parameters:
        -----------
        true_position : array-like
            True position [x, y, z]
        scenario : str
            Operational scenario ('normal', 'indoor', 'jamming', 'spoofing', 'degraded')
            
        Returns:
        --------
        tuple : (measured_position, dop, available)
        """
        true_position = np.array(true_position)
        dop = self.compute_dop(true_position)
        
        if scenario == 'indoor':
            # No GNSS signal indoors
            return None, dop, False
        
        # Base error from all sources
        total_error_std = np.sqrt(
            self.noise_std**2 + 
            self.iono_std**2 + 
            self.tropo_std**2 + 
            self.multipath_std**2
        )
        
        # Apply scenario-specific modifications
        if scenario == 'jamming':
            # Increased noise due to jamming
            total_error_std *= 3.0
            dop = {k: v * 2 for k, v in dop.items()}
            
        elif scenario == 'spoofing':
            # Return false position (spoofed)
            spoof_offset = np.array([100, 100, 50])  # Spoofed position offset
            error = np.random.normal(0, self.noise_std, 3)
            return true_position + spoof_offset + error, dop, True
            
        elif scenario == 'degraded':
            # Urban canyon - increased multipath
            total_error_std *= 1.5
            
        # Generate measurement with DOP-scaled error
        error = np.random.normal(0, total_error_std * dop['PDOP'] / 2, 3)
        measured_position = true_position + error
        
        return measured_position, dop, True

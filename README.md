# 🛰️ Alternative PNT Solutions in GNSS-Denied Environments

[![Python 3.8+](https://img.shields.io/badge/python-3.8+-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![DOI](https://img.shields.io/badge/DOI-10.5281%2Fzenodo.XXXXXXX-blue)](https://doi.org/10.5281/zenodo.XXXXXXX)

A comprehensive simulation framework for evaluating alternative Position, Navigation, and Timing (PNT) solutions in GNSS-denied and degraded environments. This repository accompanies our research paper on multi-sensor fusion for resilient positioning.

![3D Trajectory Simulation](results/figures/pnt_3d_trajectory.png)

## 📋 Table of Contents

- [Overview](#overview)
- [Features](#features)
- [Installation](#installation)
- [Quick Start](#quick-start)
- [Project Structure](#project-structure)
- [Methodology](#methodology)
- [Results](#results)
- [Citation](#citation)
- [License](#license)

## 🎯 Overview

Global Navigation Satellite Systems (GNSS) are vulnerable to:
- **Environmental denial**: Indoor environments, urban canyons
- **Jamming attacks**: RF interference causing signal loss
- **Spoofing attacks**: Counterfeit signals causing position errors

This framework evaluates and compares alternative PNT technologies:
- **GNSS** (GPS/GLONASS/Galileo simulation)
- **INS** (Inertial Navigation System with MEMS IMU)
- **UWB** (Ultra-Wideband ranging)
- **WiFi** (RSSI-based positioning)
- **EKF Fusion** (Extended Kalman Filter multi-sensor integration)

## ✨ Features

- 🔄 **2D and 3D trajectory simulation**
- 📊 **Monte Carlo analysis** for statistical validation
- 🛡️ **Spoofing/Jamming detection** algorithms
- 📈 **Sensitivity analysis** for noise parameters
- 🎨 **Publication-ready visualizations**
- 📝 **Comprehensive mathematical models**

## 🚀 Installation

### Prerequisites
- Python 3.8 or higher
- pip package manager

### Setup

```bash
# Clone the repository
git clone https://github.com/vahitcalisir-art/PNT-Solutions-in-GNSS-Denied-Environments.git
cd PNT-Solutions-in-GNSS-Denied-Environments

# Create virtual environment
python -m venv .venv

# Activate virtual environment
# Windows:
.venv\Scripts\activate
# Linux/Mac:
source .venv/bin/activate

# Install dependencies
pip install -r requirements.txt
```

## ⚡ Quick Start

### Run the Jupyter Notebook

```bash
jupyter notebook notebooks/PNT_Simulation_Notebook.ipynb
```

### Run from Python

```python
from src.sensors import GNSS, INS, UWB, WiFi
from src.fusion import EKFusion

# Initialize sensors
gnss = GNSS(noise_std=5.0)
uwb = UWB(num_anchors=6, noise_std=0.1)
ins = INS(acc_bias=0.001, gyro_bias=0.01)
wifi = WiFi(num_aps=5, noise_std=4.0)

# Create fusion system
ekf = EKFusion(sensors=[gnss, ins, uwb, wifi])

# Run simulation
results = ekf.run_simulation(duration=120, dt=0.1)
```

## 📁 Project Structure

```
PNT-Solutions-in-GNSS-Denied-Environments/
│
├── README.md                 # This file
├── LICENSE                   # MIT License
├── CITATION.cff             # Citation information
├── requirements.txt         # Python dependencies
├── .gitignore              # Git ignore rules
│
├── notebooks/               # Jupyter notebooks
│   └── PNT_Simulation_Notebook.ipynb
│
├── src/                     # Source code
│   ├── __init__.py
│   ├── sensors/            # Sensor models
│   │   ├── __init__.py
│   │   ├── gnss.py
│   │   ├── ins.py
│   │   ├── uwb.py
│   │   └── wifi.py
│   ├── fusion/             # Fusion algorithms
│   │   ├── __init__.py
│   │   └── ekf.py
│   └── detection/          # Threat detection
│       ├── __init__.py
│       └── spoofing_detector.py
│
├── results/                 # Output results
│   ├── figures/            # Generated plots
│   └── tables/             # Performance tables
│
└── docs/                    # Documentation
    └── methodology.md
```

## 📐 Methodology

### Sensor Models

| Sensor | Model | Key Parameters |
|--------|-------|----------------|
| GNSS | Pseudorange with errors | σ = 5m, DOP-based |
| INS | Strapdown navigation | Bias: 1mg acc, 1°/hr gyro |
| UWB | Two-Way Ranging | σ = 0.1m, NLOS prob = 0.2 |
| WiFi | Log-distance path loss | σ = 4dB, n = 2.5 |

### Extended Kalman Filter

State vector (9 states):
```
x = [px, py, pz, vx, vy, vz, bax, bay, baz]ᵀ
```

### Test Scenarios

1. **Normal**: Full GNSS availability
2. **Indoor**: Complete GNSS denial
3. **Jamming**: 80% signal degradation
4. **Spoofing**: False position injection
5. **Degraded**: Urban canyon conditions

## 📊 Results

### 3D Positioning Performance

| System | CEP50 (m) | CEP95 (m) | RMSE (m) |
|--------|-----------|-----------|----------|
| GNSS | 11.41 | 25.07 | 13.99 |
| UWB | **0.19** | **0.60** | **0.33** |
| WiFi | 16.11 | 37.29 | 19.90 |
| **Fusion** | **1.27** | **1.73** | **1.28** |

### Key Findings

- 📉 **89% error reduction** with fusion vs GNSS-only
- 🎯 **UWB achieves 0.19m accuracy** (best standalone)
- 🛡️ **99.6% improvement** during spoofing attacks
- ✅ **100% detection rate** for jamming/spoofing

![Performance Comparison](results/figures/pnt_publication_figure.png)

## 📚 Citation

If you use this code in your research, please cite:

```bibtex
@software{calisir2026pnt,
  author       = {Çalışır, Vahit},
  title        = {Alternative PNT Solutions in GNSS-Denied Environments},
  year         = {2026},
  publisher    = {GitHub},
  url          = {https://github.com/vahitcalisir-art/PNT-Solutions-in-GNSS-Denied-Environments}
}
```

### Related Publication

```bibtex
@article{calisir2026comparative,
  title   = {Comparative Analysis of Alternative PNT Solutions in GNSS-Denied 
             Environments: A Comprehensive Simulation-Based Study with 3D 
             Multi-Sensor Fusion},
  author  = {Çalışır, Vahit},
  journal = {[Journal Name]},
  year    = {2026},
  note    = {Under Review}
}
```

## 🤝 Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/AmazingFeature`)
3. Commit your changes (`git commit -m 'Add some AmazingFeature'`)
4. Push to the branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 📧 Contact

**Vahit Çalışır**
- GitHub: [@vahitcalisir-art](https://github.com/vahitcalisir-art)

---

⭐ If you find this repository useful, please consider giving it a star!

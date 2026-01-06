# Comparative Analysis of Alternative PNT Solutions in GNSS-Denied Environments: A Simulation-Based Study

---

## Abstract

Global Navigation Satellite Systems (GNSS) provide accurate position and timing information for numerous applications. However, GNSS signals are vulnerable to indoor environments, urban canyons, and intentional interference such as jamming and spoofing attacks. This paper presents a comprehensive simulation-based comparative analysis of alternative Position, Navigation, and Timing (PNT) solutions for GNSS-denied scenarios. We evaluate five positioning technologies—GNSS, Inertial Navigation System (INS), WiFi RSSI-based positioning, Ultra-Wideband (UWB) ranging, and Extended Kalman Filter (EKF)-based sensor fusion—across five operational scenarios: normal, indoor, jamming, spoofing, and degraded conditions. Our results demonstrate that the multi-sensor fusion approach achieves the best performance across all scenarios, with CEP50 errors ranging from 0.5m to 7.8m. Notably, the fusion system reduces position error by 99.6% compared to GNSS-only solutions during spoofing attacks. UWB technology provides the highest standalone accuracy (0.6m CEP50) for indoor environments. We also present spoofing and jamming detection algorithms with integrity scoring mechanisms. These findings highlight the critical importance of multi-sensor integration for resilient PNT in contested and denied environments.

**Keywords:** Position Navigation Timing, GNSS-denied, sensor fusion, Extended Kalman Filter, Ultra-Wideband, spoofing detection, jamming, indoor positioning

---

## 1. Introduction

### 1.1 Background

Position, Navigation, and Timing (PNT) capabilities are fundamental to modern society, enabling applications ranging from transportation and logistics to financial transactions and emergency services. Global Navigation Satellite Systems (GNSS), including GPS, GLONASS, Galileo, and BeiDou, have become the primary source of PNT information worldwide due to their global coverage, accuracy, and cost-effectiveness.

However, GNSS signals are inherently weak (approximately -130 dBm at Earth's surface) and occupy known frequency bands, making them susceptible to various threats:

1. **Environmental denial**: Indoor environments, underground facilities, and urban canyons can completely block or severely degrade GNSS signals.

2. **Jamming attacks**: High-power radio frequency interference can overwhelm GNSS receivers, causing complete signal loss.

3. **Spoofing attacks**: Sophisticated adversaries can broadcast counterfeit GNSS signals to deceive receivers into calculating false positions.

4. **Natural interference**: Ionospheric disturbances, solar activity, and multipath effects can degrade positioning accuracy.

The growing dependence on GNSS for critical infrastructure has created a significant vulnerability that necessitates the development of alternative and resilient PNT solutions.

### 1.2 Research Objectives

This study addresses the following research question:

> *"Which alternative PNT solutions effectively operate in GNSS-denied or degraded environments, and how does sensor fusion improve their performance?"*

Our specific objectives are to:
1. Develop a comprehensive simulation framework for evaluating PNT technologies
2. Compare the performance of GNSS, INS, WiFi, and UWB positioning systems
3. Implement and evaluate Extended Kalman Filter-based sensor fusion
4. Design and test spoofing/jamming detection algorithms
5. Provide quantitative performance metrics across multiple operational scenarios

### 1.3 Paper Organization

Section 2 reviews related work on alternative PNT solutions. Section 3 describes the methodology and simulation framework. Section 4 presents the experimental results. Section 5 discusses the findings and their implications. Section 6 concludes the paper with recommendations for future work.

---

## 2. Related Work

### 2.1 GNSS Vulnerabilities

The vulnerability of GNSS to interference has been extensively documented in the literature. Humphreys et al. demonstrated successful GPS spoofing attacks using civilian receivers, highlighting the ease with which adversaries can manipulate position solutions [1]. Studies have shown that low-cost jammers can deny GNSS service over areas spanning several kilometers [2].

### 2.2 Inertial Navigation Systems

INS provides self-contained navigation using accelerometers and gyroscopes. The fundamental challenge with INS is error accumulation (drift), which grows unboundedly without external corrections. Titterton and Weston provide comprehensive coverage of INS principles and error characteristics [3]. Modern MEMS-based IMUs have made INS accessible for consumer applications, though with reduced accuracy compared to tactical-grade sensors.

### 2.3 RF-Based Positioning

WiFi and Bluetooth Low Energy (BLE) positioning systems leverage existing infrastructure for indoor localization. These systems typically achieve 2-10 meter accuracy using Received Signal Strength Indicator (RSSI) measurements and fingerprinting techniques [4]. Ultra-Wideband (UWB) technology, standardized in IEEE 802.15.4z, offers significantly higher accuracy (10-30 cm) through precise time-of-flight measurements [5].

### 2.4 Sensor Fusion

Multi-sensor integration using Kalman filtering has been the standard approach for combining complementary navigation sensors. Groves provides extensive treatment of GNSS/INS integration architectures [6]. Recent work has explored the integration of additional sensors including visual odometry, LiDAR, and signals of opportunity.

---

## 3. Methodology

### 3.1 Simulation Framework

We developed a Python-based simulation framework to evaluate PNT technologies under controlled conditions. The simulation generates a 120-second figure-8 trajectory with maximum velocity of approximately 7.5 m/s, representative of pedestrian and slow vehicular motion.

### 3.2 GNSS Mathematical Model

#### 3.2.1 Satellite Orbital Dynamics

Each satellite $i$ follows a circular orbit with position given by:

$$x_i(t) = R_{orbit} \cdot \cos(\omega_i t + \phi_i) \cdot \cos(\Omega_i)$$

$$y_i(t) = R_{orbit} \cdot \cos(\omega_i t + \phi_i) \cdot \sin(\Omega_i)$$

$$z_i(t) = R_{orbit} \cdot \sin(\omega_i t + \phi_i) \cdot \sin(i_{incl})$$

where:
- $R_{orbit} = 26,559.7$ km is the orbital radius
- $\omega_i = \frac{2\pi}{T_{orbit}}$ is the angular velocity ($T_{orbit} = 12$ hours)
- $\phi_i$ is the initial phase angle of satellite $i$
- $\Omega_i$ is the right ascension of ascending node
- $i_{incl} = 55°$ is the orbital inclination

#### 3.2.2 Pseudorange Measurement Model

The pseudorange observation from receiver to satellite $i$ is:

$$\rho_i = r_i + c \cdot \delta t_u - c \cdot \delta t^{(i)} + I_i + T_i + M_i + \epsilon_i$$

where the geometric range is:

$$r_i = \sqrt{(x_u - x_i)^2 + (y_u - y_i)^2 + (z_u - z_i)^2}$$

**Error Components:**
- $c \cdot \delta t_u$: Receiver clock bias ($c = 299,792,458$ m/s)
- $c \cdot \delta t^{(i)}$: Satellite clock error (corrected via navigation message)
- $I_i$: Ionospheric delay, modeled as $I_i \sim \mathcal{N}(0, \sigma_I^2)$, $\sigma_I = 5$ m
- $T_i$: Tropospheric delay, $T_i \sim \mathcal{N}(0, \sigma_T^2)$, $\sigma_T = 2$ m
- $M_i$: Multipath error, $M_i \sim \mathcal{N}(0, \sigma_M^2)$, $\sigma_M = 2$ m
- $\epsilon_i$: Thermal noise, $\epsilon_i \sim \mathcal{N}(0, \sigma_\epsilon^2)$, $\sigma_\epsilon = 5$ m

#### 3.2.3 Position Estimation via Least Squares

The linearized observation equation for $n$ satellites:

$$\delta \boldsymbol{\rho} = \mathbf{H} \delta \mathbf{x} + \mathbf{v}$$

where the design matrix $\mathbf{H}$ is:

$$\mathbf{H} = \begin{bmatrix} -\frac{x_u - x_1}{r_1} & -\frac{y_u - y_1}{r_1} & -\frac{z_u - z_1}{r_1} & 1 \\ -\frac{x_u - x_2}{r_2} & -\frac{y_u - y_2}{r_2} & -\frac{z_u - z_2}{r_2} & 1 \\ \vdots & \vdots & \vdots & \vdots \\ -\frac{x_u - x_n}{r_n} & -\frac{y_u - y_n}{r_n} & -\frac{z_u - z_n}{r_n} & 1 \end{bmatrix}$$

The least squares solution:

$$\delta \hat{\mathbf{x}} = (\mathbf{H}^T \mathbf{H})^{-1} \mathbf{H}^T \delta \boldsymbol{\rho}$$

#### 3.2.4 Geometric Dilution of Precision (GDOP)

The covariance matrix of the position solution:

$$\mathbf{Q} = (\mathbf{H}^T \mathbf{H})^{-1} = \begin{bmatrix} q_{xx} & q_{xy} & q_{xz} & q_{xt} \\ q_{xy} & q_{yy} & q_{yz} & q_{yt} \\ q_{xz} & q_{yz} & q_{zz} & q_{zt} \\ q_{xt} & q_{yt} & q_{zt} & q_{tt} \end{bmatrix}$$

DOP values are computed as:

$$GDOP = \sqrt{q_{xx} + q_{yy} + q_{zz} + q_{tt}}$$

$$PDOP = \sqrt{q_{xx} + q_{yy} + q_{zz}}$$

$$HDOP = \sqrt{q_{xx} + q_{yy}}$$

$$VDOP = \sqrt{q_{zz}}$$

$$TDOP = \sqrt{q_{tt}}$$

The position error standard deviation is:

$$\sigma_{pos} = UERE \times DOP$$

where $UERE$ (User Equivalent Range Error) is the root-sum-square of all range error sources.

### 3.3 Inertial Navigation System (INS) Mathematical Model

#### 3.3.1 IMU Sensor Models

**Accelerometer Model:**

The accelerometer measures specific force with errors:

$$\tilde{\mathbf{f}}^b = \mathbf{f}^b + \mathbf{b}_a + \mathbf{S}_a \mathbf{f}^b + \mathbf{M}_a \mathbf{f}^b + \mathbf{w}_a$$

Simplified model used in simulation:

$$\tilde{\mathbf{f}}^b = \mathbf{f}^b + \mathbf{b}_a + \mathbf{w}_a$$

where:
- $\mathbf{f}^b$: True specific force in body frame (m/s²)
- $\mathbf{b}_a$: Accelerometer bias, $\mathbf{b}_a \sim \mathcal{N}(0, \sigma_{b_a}^2)$
- $\mathbf{w}_a$: White noise, $\mathbf{w}_a \sim \mathcal{N}(0, \sigma_a^2)$

**Gyroscope Model:**

The gyroscope measures angular rate with errors:

$$\tilde{\boldsymbol{\omega}}^b = \boldsymbol{\omega}^b + \mathbf{b}_g + \mathbf{w}_g$$

where:
- $\boldsymbol{\omega}^b$: True angular velocity in body frame (rad/s)
- $\mathbf{b}_g$: Gyroscope bias with random walk
- $\mathbf{w}_g$: Angular random walk noise

**Bias Dynamics:**

Sensor biases evolve as random walk processes:

$$\dot{\mathbf{b}}_a = \mathbf{w}_{b_a}, \quad \mathbf{w}_{b_a} \sim \mathcal{N}(0, \sigma_{rw_a}^2)$$

$$\dot{\mathbf{b}}_g = \mathbf{w}_{b_g}, \quad \mathbf{w}_{b_g} \sim \mathcal{N}(0, \sigma_{rw_g}^2)$$

#### 3.3.2 IMU Grade Specifications

| Parameter | Consumer | Tactical | Navigation |
|-----------|----------|----------|------------|
| $\sigma_{b_a}$ (mg) | 50 | 1 | 0.01 |
| $\sigma_a$ (mg/√Hz) | 1.0 | 0.1 | 0.01 |
| $\sigma_{b_g}$ (°/hr) | 100 | 1 | 0.001 |
| $\sigma_g$ (°/hr/√Hz) | 0.1 | 0.01 | 0.001 |
| $\sigma_{rw_g}$ (°/√hr) | 0.5 | 0.05 | 0.0001 |

#### 3.3.3 Strapdown Navigation Equations

**Attitude Update (Quaternion Representation):**

$$\dot{\mathbf{q}} = \frac{1}{2} \mathbf{q} \otimes \boldsymbol{\omega}^b$$

Discrete-time update:

$$\mathbf{q}_{k+1} = \mathbf{q}_k \otimes \Delta \mathbf{q}$$

where:

$$\Delta \mathbf{q} = \begin{bmatrix} \cos(\frac{|\Delta \boldsymbol{\theta}|}{2}) \\ \frac{\Delta \boldsymbol{\theta}}{|\Delta \boldsymbol{\theta}|} \sin(\frac{|\Delta \boldsymbol{\theta}|}{2}) \end{bmatrix}, \quad \Delta \boldsymbol{\theta} = \boldsymbol{\omega}^b \Delta t$$

**Direction Cosine Matrix (DCM):**

$$\mathbf{C}_b^n = \begin{bmatrix} 1-2(q_2^2+q_3^2) & 2(q_1q_2-q_0q_3) & 2(q_1q_3+q_0q_2) \\ 2(q_1q_2+q_0q_3) & 1-2(q_1^2+q_3^2) & 2(q_2q_3-q_0q_1) \\ 2(q_1q_3-q_0q_2) & 2(q_2q_3+q_0q_1) & 1-2(q_1^2+q_2^2) \end{bmatrix}$$

**Velocity Update:**

$$\mathbf{v}^n_{k+1} = \mathbf{v}^n_k + \Delta t \left( \mathbf{C}_b^n \tilde{\mathbf{f}}^b - \mathbf{g}^n \right)$$

where $\mathbf{g}^n = [0, 0, 9.81]^T$ m/s² is gravity in navigation frame.

**Position Update:**

$$\mathbf{p}^n_{k+1} = \mathbf{p}^n_k + \Delta t \cdot \mathbf{v}^n_k + \frac{\Delta t^2}{2} \left( \mathbf{C}_b^n \tilde{\mathbf{f}}^b - \mathbf{g}^n \right)$$

#### 3.3.4 INS Error Propagation

Position error growth for a stationary IMU is approximately:

$$\delta p(t) \approx \frac{1}{2} b_a t^2 + \frac{1}{6} \omega_E b_g t^3$$

where $\omega_E$ is Earth's rotation rate. For tactical-grade IMU:

$$\delta p(120s) \approx \frac{1}{2} (0.01)(120)^2 = 72 \text{ m (accelerometer)}$$

Additional drift from gyroscope errors accumulates attitude errors that couple with gravity.

### 3.4 WiFi RSSI Positioning Mathematical Model

#### 3.4.1 Log-Distance Path Loss Model

The received signal strength at distance $d$ from access point $i$:

$$RSSI_i(d) = P_{tx} - 10n\log_{10}\left(\frac{d}{d_0}\right) + X_\sigma$$

where:
- $P_{tx} = -40$ dBm: Transmit power at reference distance $d_0 = 1$ m
- $n = 2.5$: Path loss exponent (indoor environment)
- $X_\sigma \sim \mathcal{N}(0, \sigma_s^2)$: Shadow fading, $\sigma_s = 4$ dB

#### 3.4.2 Distance Estimation from RSSI

Inverting the path loss model:

$$\hat{d}_i = d_0 \cdot 10^{\frac{P_{tx} - RSSI_i}{10n}}$$

The distance estimation error variance:

$$\sigma_d^2 = \left(\frac{d \cdot \ln(10) \cdot \sigma_s}{10n}\right)^2$$

#### 3.4.3 Weighted Trilateration

For $m$ access points at known positions $(x_i, y_i)$, the position estimate minimizes:

$$\hat{\mathbf{p}} = \arg\min_{\mathbf{p}} \sum_{i=1}^{m} w_i \left( \|\mathbf{p} - \mathbf{p}_i\| - \hat{d}_i \right)^2$$

Weights are inversely proportional to distance variance:

$$w_i = \frac{1}{\sigma_{d_i}^2} = \frac{(10n)^2}{(d_i \cdot \ln(10) \cdot \sigma_s)^2}$$

**Linearized Solution:**

Subtracting the last equation from others:

$$\mathbf{A}\mathbf{p} = \mathbf{b}$$

where:

$$\mathbf{A} = 2\begin{bmatrix} x_1 - x_m & y_1 - y_m \\ x_2 - x_m & y_2 - y_m \\ \vdots & \vdots \\ x_{m-1} - x_m & y_{m-1} - y_m \end{bmatrix}$$

$$\mathbf{b} = \begin{bmatrix} \hat{d}_m^2 - \hat{d}_1^2 + x_1^2 - x_m^2 + y_1^2 - y_m^2 \\ \hat{d}_m^2 - \hat{d}_2^2 + x_2^2 - x_m^2 + y_2^2 - y_m^2 \\ \vdots \\ \hat{d}_m^2 - \hat{d}_{m-1}^2 + x_{m-1}^2 - x_m^2 + y_{m-1}^2 - y_m^2 \end{bmatrix}$$

Weighted least squares solution:

$$\hat{\mathbf{p}} = (\mathbf{A}^T \mathbf{W} \mathbf{A})^{-1} \mathbf{A}^T \mathbf{W} \mathbf{b}$$

#### 3.4.4 Cramér-Rao Lower Bound for WiFi Positioning

The theoretical lower bound on position estimation variance:

$$\sigma_{CRLB}^2 \geq \text{tr}\left([\mathbf{J}(\mathbf{p})]^{-1}\right)$$

where the Fisher Information Matrix:

$$\mathbf{J}(\mathbf{p}) = \sum_{i=1}^{m} \frac{1}{\sigma_{d_i}^2} \frac{\partial d_i}{\partial \mathbf{p}} \left(\frac{\partial d_i}{\partial \mathbf{p}}\right)^T$$

### 3.5 Ultra-Wideband (UWB) Positioning Mathematical Model

#### 3.5.1 Two-Way Ranging (TWR) Protocol

The Time-of-Flight (ToF) measurement between tag and anchor $i$:

$$\tau_i = \frac{T_{round} - T_{reply}}{2}$$

where $T_{round}$ is the round-trip time and $T_{reply}$ is the anchor processing delay.

Distance estimate:

$$\hat{d}_i = c \cdot \tau_i$$

#### 3.5.2 UWB Ranging Error Model

**Line-of-Sight (LOS) Conditions:**

$$\hat{d}_i = d_i + \epsilon_{LOS}, \quad \epsilon_{LOS} \sim \mathcal{N}(0, \sigma_{UWB}^2)$$

where $\sigma_{UWB} = 0.1$ m for IEEE 802.15.4z compliant devices.

**Non-Line-of-Sight (NLOS) Conditions:**

NLOS introduces positive bias due to signal path lengthening:

$$\hat{d}_i = d_i + b_{NLOS} + \epsilon_{NLOS}$$

where:
- $b_{NLOS} = 0.5$ m: Mean NLOS bias
- $\epsilon_{NLOS} \sim \mathcal{N}(0, (2\sigma_{UWB})^2)$: Increased noise in NLOS

**NLOS Probability Model:**

$$P(NLOS) = p_{NLOS} = 0.2$$

The overall range measurement distribution is a mixture:

$$p(\hat{d}_i | d_i) = (1-p_{NLOS}) \cdot \mathcal{N}(d_i, \sigma_{UWB}^2) + p_{NLOS} \cdot \mathcal{N}(d_i + b_{NLOS}, 4\sigma_{UWB}^2)$$

#### 3.5.3 Multilateration Algorithm

For 2D positioning with $n \geq 3$ anchors, the nonlinear system:

$$\begin{cases} (x - x_1)^2 + (y - y_1)^2 = \hat{d}_1^2 \\ (x - x_2)^2 + (y - y_2)^2 = \hat{d}_2^2 \\ \vdots \\ (x - x_n)^2 + (y - y_n)^2 = \hat{d}_n^2 \end{cases}$$

**Gauss-Newton Iterative Solution:**

$$\mathbf{x}_{k+1} = \mathbf{x}_k - (\mathbf{J}^T \mathbf{J})^{-1} \mathbf{J}^T \mathbf{r}(\mathbf{x}_k)$$

where the Jacobian matrix:

$$\mathbf{J} = \begin{bmatrix} \frac{x - x_1}{\hat{d}_1} & \frac{y - y_1}{\hat{d}_1} \\ \frac{x - x_2}{\hat{d}_2} & \frac{y - y_2}{\hat{d}_2} \\ \vdots & \vdots \\ \frac{x - x_n}{\hat{d}_n} & \frac{y - y_n}{\hat{d}_n} \end{bmatrix}$$

and residual vector:

$$\mathbf{r}(\mathbf{x}) = \begin{bmatrix} \|\mathbf{x} - \mathbf{p}_1\| - \hat{d}_1 \\ \|\mathbf{x} - \mathbf{p}_2\| - \hat{d}_2 \\ \vdots \\ \|\mathbf{x} - \mathbf{p}_n\| - \hat{d}_n \end{bmatrix}$$

#### 3.5.4 Geometric Dilution of Precision for UWB

$$GDOP_{UWB} = \sqrt{\text{tr}\left((\mathbf{J}^T\mathbf{J})^{-1}\right)}$$

Optimal anchor placement minimizes GDOP by surrounding the coverage area.

### 3.6 Extended Kalman Filter (EKF) Sensor Fusion Mathematical Model

#### 3.6.1 State Vector Definition

The EKF state vector consists of 9 states:

$$\mathbf{x} = \begin{bmatrix} \mathbf{p}^n \\ \mathbf{v}^n \\ \mathbf{b}_a \end{bmatrix} = \begin{bmatrix} x & y & z & v_x & v_y & v_z & b_{ax} & b_{ay} & b_{az} \end{bmatrix}^T$$

where:
- $\mathbf{p}^n = [x, y, z]^T$: Position in navigation frame (m)
- $\mathbf{v}^n = [v_x, v_y, v_z]^T$: Velocity in navigation frame (m/s)
- $\mathbf{b}_a = [b_{ax}, b_{ay}, b_{az}]^T$: Accelerometer bias (m/s²)

#### 3.6.2 System Dynamics Model

**Continuous-Time State Equation:**

$$\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}, \mathbf{u}) + \mathbf{w}$$

$$\begin{bmatrix} \dot{\mathbf{p}}^n \\ \dot{\mathbf{v}}^n \\ \dot{\mathbf{b}}_a \end{bmatrix} = \begin{bmatrix} \mathbf{v}^n \\ \mathbf{C}_b^n (\tilde{\mathbf{f}}^b - \mathbf{b}_a) - \mathbf{g}^n \\ \mathbf{0} \end{bmatrix} + \begin{bmatrix} \mathbf{0} \\ \mathbf{w}_v \\ \mathbf{w}_b \end{bmatrix}$$

**Discrete-Time State Transition:**

$$\mathbf{x}_{k+1} = \mathbf{F}_k \mathbf{x}_k + \mathbf{B}_k \mathbf{u}_k + \mathbf{w}_k$$

State transition matrix (linearized):

$$\mathbf{F}_k = \begin{bmatrix} \mathbf{I}_3 & \Delta t \cdot \mathbf{I}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{I}_3 & -\Delta t \cdot \mathbf{C}_b^n \\ \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{I}_3 \end{bmatrix}$$

Control input matrix:

$$\mathbf{B}_k = \begin{bmatrix} \frac{\Delta t^2}{2} \mathbf{C}_b^n \\ \Delta t \cdot \mathbf{C}_b^n \\ \mathbf{0}_3 \end{bmatrix}$$

#### 3.6.3 Process Noise Covariance

$$\mathbf{Q}_k = \begin{bmatrix} \sigma_p^2 \mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \sigma_v^2 \mathbf{I}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & \sigma_b^2 \mathbf{I}_3 \end{bmatrix}$$

where:
- $\sigma_p^2 = 0.1$ m²: Position process noise
- $\sigma_v^2 = 0.01$ m²/s²: Velocity process noise
- $\sigma_b^2 = 0.001$ m²/s⁴: Bias random walk noise

#### 3.6.4 Measurement Models

**GNSS Position Measurement:**

$$\mathbf{z}_{GNSS} = \mathbf{H}_{GNSS} \mathbf{x} + \mathbf{v}_{GNSS}$$

$$\mathbf{H}_{GNSS} = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 \end{bmatrix}$$

$$\mathbf{R}_{GNSS} = (5 \times DOP)^2 \mathbf{I}_3$$

**UWB Position Measurement:**

$$\mathbf{z}_{UWB} = \mathbf{H}_{UWB} \mathbf{x} + \mathbf{v}_{UWB}$$

$$\mathbf{H}_{UWB} = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 \end{bmatrix}$$

$$\mathbf{R}_{UWB} = \sigma_{UWB}^2 \mathbf{I}_3 = 0.25 \mathbf{I}_3$$

**WiFi Position Measurement:**

$$\mathbf{z}_{WiFi} = \mathbf{H}_{WiFi} \mathbf{x} + \mathbf{v}_{WiFi}$$

$$\mathbf{H}_{WiFi} = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 \end{bmatrix}$$

$$\mathbf{R}_{WiFi} = \sigma_{WiFi}^2 \mathbf{I}_3 = 25 \mathbf{I}_3$$

#### 3.6.5 EKF Algorithm

**Prediction Step:**

$$\hat{\mathbf{x}}_{k|k-1} = \mathbf{F}_k \hat{\mathbf{x}}_{k-1|k-1} + \mathbf{B}_k \mathbf{u}_k$$

$$\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^T + \mathbf{Q}_k$$

**Update Step:**

Innovation:
$$\mathbf{y}_k = \mathbf{z}_k - \mathbf{H}_k \hat{\mathbf{x}}_{k|k-1}$$

Innovation covariance:
$$\mathbf{S}_k = \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^T + \mathbf{R}_k$$

Kalman gain:
$$\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}_k^T \mathbf{S}_k^{-1}$$

State update:
$$\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k \mathbf{y}_k$$

Covariance update (Joseph form for numerical stability):
$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k) \mathbf{P}_{k|k-1} (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)^T + \mathbf{K}_k \mathbf{R}_k \mathbf{K}_k^T$$

#### 3.6.6 Adaptive Measurement Selection

The fusion algorithm dynamically selects measurements based on availability and quality:

$$\mathbf{z}_k = \begin{cases} \mathbf{z}_{GNSS} & \text{if } DOP < 5 \text{ and not spoofed} \\ \mathbf{z}_{UWB} & \text{if UWB available} \\ \mathbf{z}_{WiFi} & \text{if WiFi available} \\ \text{INS only} & \text{otherwise} \end{cases}$$

Measurement noise is adjusted based on source reliability:

$$\mathbf{R}_k = \text{diag}(\sigma_1^2, \sigma_2^2, \sigma_3^2) \cdot \frac{1}{\text{integrity score}}$$

### 3.7 Spoofing and Jamming Detection Mathematical Model

#### 3.7.1 Position Jump Detection

**Velocity Consistency Check:**

The implied velocity between consecutive position fixes:

$$v_{implied} = \frac{\|\mathbf{p}_k - \mathbf{p}_{k-1}\|}{\Delta t}$$

Detection criterion:

$$\text{Spoofing Alert} = \begin{cases} 1 & \text{if } v_{implied} > v_{max} \\ 0 & \text{otherwise} \end{cases}$$

where $v_{max} = 50$ m/s is the maximum reasonable velocity threshold.

#### 3.7.2 DOP Anomaly Detection

**Sudden DOP Change:**

$$\Delta DOP_k = |DOP_k - DOP_{k-1}|$$

$$\text{DOP Anomaly} = \begin{cases} 1 & \text{if } \Delta DOP_k > \tau_{DOP} \\ 0 & \text{otherwise} \end{cases}$$

where $\tau_{DOP} = 5$ is the DOP change threshold.

**Suspiciously Good DOP (Spoofing Indicator):**

Spoofing attacks often present artificially perfect geometry:

$$\text{Perfect DOP Alert} = \begin{cases} 1 & \text{if } DOP < 1.0 \\ 0 & \text{otherwise} \end{cases}$$

**Degraded DOP (Jamming Indicator):**

$$\text{Jamming Alert} = \begin{cases} 1 & \text{if } DOP > 20 \\ 0 & \text{otherwise} \end{cases}$$

#### 3.7.3 Integrity Score Computation

The integrity score $I \in [0, 1]$ quantifies measurement trustworthiness:

**DOP-Based Component:**

$$I_{DOP} = \begin{cases} 0.0 & \text{if } DOP > 50 \\ \frac{50 - DOP}{50} & \text{if } 1 \leq DOP \leq 50 \\ 0.8 & \text{if } DOP < 1 \text{ (suspicious)} \end{cases}$$

**DOP Stability Component:**

$$\bar{DOP} = \frac{1}{N} \sum_{i=k-N+1}^{k} DOP_i$$

$$\sigma_{DOP} = \sqrt{\frac{1}{N} \sum_{i=k-N+1}^{k} (DOP_i - \bar{DOP})^2}$$

$$I_{stability} = \max\left(0, 1 - \frac{\sigma_{DOP}}{10}\right)$$

**Combined Integrity Score:**

$$I = 0.6 \cdot I_{DOP} + 0.4 \cdot I_{stability}$$

#### 3.7.4 Multi-Sensor Cross-Validation

**Innovation-Based Fault Detection:**

The normalized innovation squared (NIS):

$$\chi^2_k = \mathbf{y}_k^T \mathbf{S}_k^{-1} \mathbf{y}_k$$

Under nominal conditions, $\chi^2_k \sim \chi^2(m)$ where $m$ is measurement dimension.

Fault detection threshold at confidence level $1-\alpha$:

$$\text{Fault Detected} = \begin{cases} 1 & \text{if } \chi^2_k > \chi^2_{m,\alpha} \\ 0 & \text{otherwise} \end{cases}$$

**Position Consistency Check:**

Cross-validate GNSS with alternative sources:

$$e_{cross} = \|\mathbf{p}_{GNSS} - \mathbf{p}_{alt}\|$$

$$\text{Inconsistency} = \begin{cases} 1 & \text{if } e_{cross} > 3(\sigma_{GNSS} + \sigma_{alt}) \\ 0 & \text{otherwise} \end{cases}$$

#### 3.7.5 Spoofing Attack Model

The simulated spoofing attack injects false position offset:

$$\mathbf{p}_{spoofed} = \mathbf{p}_{true} + \boldsymbol{\delta}_{spoof}$$

where:

$$\boldsymbol{\delta}_{spoof} = [100, 100, 0]^T \text{ meters}$$

This creates a systematic position bias that the detection algorithm identifies through:
1. Sudden position jump at attack onset
2. Inconsistency with UWB/WiFi measurements
3. Artificially good DOP values

### 3.8 Test Scenarios

| Scenario | Description | GNSS Available | Jamming Level | Spoofing |
|----------|-------------|----------------|---------------|----------|
| Normal | Nominal operation | Yes | 0% | No |
| Indoor | Complete GNSS denial | No | N/A | No |
| Jamming | 80% signal degradation | Yes (degraded) | 80% | No |
| Spoofing | False position injection | Yes (corrupted) | 0% | Yes |
| Degraded | Urban canyon conditions | Yes (degraded) | 30% | No |

### 3.9 Performance Metrics

- **Mean Error**: Average position error over trajectory
- **Standard Deviation**: Error variability
- **CEP50**: Circular Error Probable (50th percentile)
- **CEP95**: 95th percentile error
- **RMSE**: Root Mean Square Error

---

## 4. Results

### 4.1 Overall Performance Comparison

Table 1 presents the CEP50 position error (in meters) for each system across all scenarios.

**Table 1: CEP50 Position Error (meters)**

| System | Normal | Indoor | Jamming | Spoofing | Degraded |
|--------|--------|--------|---------|----------|----------|
| GNSS | 11.3 | N/A | 69.4 | 144.4 | 32.4 |
| INS | 17712 | 17730 | 17738 | 17784 | 17747 |
| WiFi | 17.9 | 16.7 | 18.0 | 18.3 | 18.1 |
| UWB | 0.6 | 0.6 | 0.6 | 0.6 | 0.6 |
| **Fusion** | **1.9** | **0.5** | **7.8** | **0.5** | **5.4** |

### 4.2 GNSS Vulnerability Analysis

GNSS performance degrades significantly under attack conditions:
- **Jamming**: 80% signal degradation increases error from 11.3m to 69.4m (6.1× increase)
- **Spoofing**: Position error increases to 144.4m (12.8× increase), with the receiver reporting incorrect position
- **Indoor**: Complete signal loss renders GNSS unusable

### 4.3 INS Drift Characteristics

Standalone INS exhibits rapid error growth due to sensor biases and noise integration. After 120 seconds, position drift exceeds 17 km for tactical-grade IMU. This demonstrates the critical need for external aiding in INS systems.

### 4.4 Alternative Positioning Systems

**WiFi RSSI Positioning:**
- Consistent performance across scenarios (CEP50: 16.7-18.3m)
- Unaffected by GNSS threats
- Limited accuracy due to signal propagation variability

**UWB Ranging:**
- Excellent accuracy in all scenarios (CEP50: 0.6m)
- Robust to GNSS interference
- Provides reliable indoor positioning

### 4.5 Sensor Fusion Performance

The EKF-based fusion system achieves superior performance:
- **Normal conditions**: 1.9m CEP50 (6× better than GNSS alone)
- **Indoor**: 0.5m CEP50 (enabled by UWB integration)
- **Jamming**: 7.8m CEP50 (9× better than degraded GNSS)
- **Spoofing**: 0.5m CEP50 (289× better than corrupted GNSS)

The fusion system successfully rejects spoofed GNSS measurements by recognizing position inconsistencies and switching to alternative sources.

### 4.6 Detection Algorithm Performance

The spoofing/jamming detection system successfully:
- Detected position jumps during spoofing attack onset
- Generated alerts within one measurement cycle
- Reduced integrity score from 0.95 (normal) to 0.30 (spoofing) and 0.40 (jamming)

---

## 5. Discussion

### 5.1 Key Findings

1. **No single PNT system provides universal coverage**: Each technology has distinct strengths and limitations. GNSS offers wide-area coverage but is vulnerable to interference. INS provides continuous availability but suffers from drift. UWB offers high accuracy but requires infrastructure.

2. **Sensor fusion is essential for resilient PNT**: The multi-sensor approach maintains sub-10m accuracy across all tested scenarios, including complete GNSS denial. The ability to dynamically switch between sources provides graceful degradation rather than complete failure.

3. **UWB is the preferred technology for indoor positioning**: With CEP50 accuracy of 0.6m, UWB significantly outperforms WiFi (16.7m) for applications requiring high precision indoors.

4. **Spoofing poses greater risk than jamming**: While jamming causes obvious signal degradation that can trigger failover to backup systems, spoofing provides seemingly valid but incorrect positions. Detection algorithms are crucial for identifying spoofing attacks.

### 5.2 Practical Implications

For system designers and operators:

- **Critical applications** should implement multi-sensor fusion rather than relying on GNSS alone
- **Indoor environments** should deploy UWB infrastructure where high accuracy is required
- **Security-sensitive applications** must incorporate spoofing detection and integrity monitoring
- **Graceful degradation** architectures should be designed to maintain operation during partial sensor failures

### 5.3 Limitations

This study has several limitations:
- Simulation-based evaluation may not capture all real-world effects
- Limited to static anchor configurations
- Did not evaluate visual odometry or signals of opportunity
- Detection algorithms may require tuning for specific operational environments

---

## 6. Conclusion

This paper presented a comprehensive simulation-based analysis of alternative PNT solutions for GNSS-denied environments. Our results demonstrate that:

1. GNSS is vulnerable to environmental denial, jamming (6× error increase), and spoofing (13× error increase)

2. UWB provides the best standalone accuracy (0.6m CEP50) for indoor positioning

3. EKF-based sensor fusion achieves the best overall performance, with error reductions of up to 99.6% compared to GNSS-only solutions during spoofing attacks

4. Spoofing and jamming detection algorithms can successfully identify attacks and maintain system integrity

These findings underscore the critical importance of developing and deploying resilient PNT systems that integrate multiple complementary technologies. As GNSS dependence continues to grow, investment in alternative PNT infrastructure and multi-sensor fusion capabilities will be essential for maintaining reliable positioning services in contested and denied environments.

### Future Work

Future research directions include:
- Integration of visual-inertial odometry (VIO)
- Evaluation of 5G positioning capabilities
- Machine learning approaches for NLOS detection and spoofing identification
- Field validation of simulation results
- Investigation of quantum navigation sensors

---

## References

[1] T. E. Humphreys, B. M. Ledvina, M. L. Psiaki, B. W. O'Hanlon, and P. M. Kintner, "Assessing the spoofing threat: Development of a portable GPS civilian spoofer," in *Proc. ION GNSS*, 2008, pp. 2314-2325.

[2] R. H. Mitch, R. C. Dougherty, M. L. Psiaki, S. P. Powell, B. W. O'Hanlon, J. A. Bhatti, and T. E. Humphreys, "Signal characteristics of civil GPS jammers," in *Proc. ION GNSS*, 2011, pp. 1907-1919.

[3] D. Titterton and J. Weston, *Strapdown Inertial Navigation Technology*, 2nd ed. Reston, VA: AIAA, 2004.

[4] F. Zafari, A. Gkelias, and K. K. Leung, "A survey of indoor localization systems and technologies," *IEEE Commun. Surveys Tuts.*, vol. 21, no. 3, pp. 2568-2599, 2019.

[5] IEEE Standard 802.15.4z-2020, "IEEE Standard for Low-Rate Wireless Networks—Amendment 1: Enhanced Ultra Wideband (UWB) Physical Layers (PHYs) and Associated Ranging Techniques," 2020.

[6] P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed. Boston: Artech House, 2013.

[7] E. D. Kaplan and C. J. Hegarty, *Understanding GPS/GNSS: Principles and Applications*, 3rd ed. Boston: Artech House, 2017.

[8] C. Fernández-Prades, L. Lo Presti, and E. Falletti, "Satellite radiolocalization from GPS to GNSS and beyond: Novel technologies and applications for civil mass market," *Proc. IEEE*, vol. 99, no. 11, pp. 1882-1904, 2011.

---

## Appendix A: Simulation Parameters

### A.1 GNSS Parameters
- Number of satellites: 8
- Orbital radius: 26,559.7 km
- Orbital period: 12 hours
- Pseudorange noise (normal): 5 m (1σ)
- Ionospheric error: 5 m (1σ)
- Tropospheric error: 2 m (1σ)
- Multipath error: 2 m (1σ)

### A.2 IMU Parameters (Tactical Grade)
- Accelerometer bias stability: 1 mg
- Accelerometer noise density: 0.1 mg/√Hz
- Gyroscope bias stability: 1°/hr
- Gyroscope noise density: 0.01°/hr/√Hz
- Gyroscope random walk: 0.05°/√hr

### A.3 WiFi Parameters
- Number of access points: 5
- Transmit power (1m reference): -40 dBm
- Path loss exponent: 2.5
- Shadow fading: 4 dB (1σ)

### A.4 UWB Parameters
- Number of anchors: 4
- Ranging accuracy (LOS): 10 cm (1σ)
- NLOS probability: 20%
- NLOS bias: 50 cm

### A.5 EKF Parameters
- State dimension: 9
- Process noise (position): 0.1 m²
- Process noise (velocity): 0.01 m²/s²
- Process noise (bias): 0.001 m²/s⁴
- Update rate: 10 Hz

---

*Corresponding author: [Your Name]*
*Affiliation: [Your Institution]*
*Email: [Your Email]*


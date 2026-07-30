# 🎯 Smart Mechatronic Launcher

<div align="center">

### 3D Multi-Target Tracking • Computer Vision • Intelligent Launch Control • MATLAB Integration

<a href="https://www.python.org/">
  <img src="https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white"/>
</a>
<a href="https://www.mathworks.com/products/matlab.html">
  <img src="https://img.shields.io/badge/MATLAB-FF6F00?style=for-the-badge&logo=mathworks&logoColor=white"/>
</a>
<a href="https://opencv.org/">
  <img src="https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white"/>
</a>
<a href="https://numpy.org/">
  <img src="https://img.shields.io/badge/NumPy-013243?style=for-the-badge&logo=numpy&logoColor=white"/>
</a>
<a href="https://scipy.org/">
  <img src="https://img.shields.io/badge/SciPy-8CAAE6?style=for-the-badge&logo=scipy&logoColor=white"/>
</a>

<br/><br/>

<img src="https://img.shields.io/github/stars/MohammadrezaAfraz/Smart-Mechatronic-Launcher?style=social"/>
<img src="https://img.shields.io/github/forks/MohammadrezaAfraz/Smart-Mechatronic-Launcher?style=social"/>

</div>

---

## 📌 Project Overview

**Smart Mechatronic Launcher** is a multidisciplinary engineering project focused on the conceptual design, software development, and numerical simulation of an **intelligent 3D multi-target tracking and smart launching system**.

The project integrates:

- 👁️ **Computer Vision**
- 🌐 **Real-Time Networking**
- 🎛️ **Digital Control Systems**
- 🎯 **Ballistic Trajectory Estimation**
- 📊 **MATLAB Visualization & Validation**

The main goal is to demonstrate how visual sensing and modern control algorithms can cooperate to create a robust targeting and launching framework suitable for **academic research, engineering education, and advanced mechatronic applications**.

---

## ⚙️ Engineering Objectives

### 👁️ Vision-Based Localization
- HSV color segmentation
- Contour extraction and filtering
- Fast moving object tracking in 3D space using OpenCV

### 🌐 Real-Time Telemetry
- UDP communication between Python and MATLAB
- Low-latency coordinate streaming
- Lightweight network architecture

### 🎮 Digital Control Implementation
- PID controller design in the Z-domain
- Tustin discretization
- Stability analysis under communication delays

### 🎯 Predictive Ballistic Interception
- Kinematic trajectory estimation
- Gravity compensation
- Monte Carlo variance validation

### 🧩 Modular Extensibility
- Independent perception layer
- Independent communication layer
- Independent control layer
- Easy hardware deployment

---

## 🚀 Key Features

### 👁️ Computer Vision & Perception

- Camera angular calibration
- Focal length estimation
- Pinhole camera modeling
- Dual-band HSV filtering
- Morphological processing
- Geometric contour validation
- Real-time UDP broadcasting

### 🎛️ Control Systems & Simulation

- Zero-Order Hold (ZOH) discretization
- Trapezoidal approximations
- Disturbance rejection analysis
- Flywheel recovery evaluation
- Bode frequency response
- Z-plane root-locus analysis

### 📊 MATLAB Monitoring & 3D Visualization

- Live 3D trajectory plotting
- Circular path buffering
- Spatial heatmaps
- Predictive interception animation
- Direct-hit validation
- Post-impact reaction simulation

---

## 📂 Repository Structure

```text

📦 Smart-Mechatronic-Launcher

┣ 📂 src

┃ ┣ 📂 computer-vision

┃ ┃ ┣ 📜 1_angular_calibration.py

┃ ┃ ┣ 📜 2_focal_calibration.py

┃ ┃ ┣ 📜 tracking_3d_ball.py

┃ ┃ ┣ 📜 tracking_3d_udp.py

┃ ┃ ┣ 📜 realtime_tracker_plotter.m

┃ ┃ ┗ 📜 realtime_tracker_plotter_ball.m

┃ ┗ 📂 control-simulation

┃   ┣ 📜 DIRECT_HIT.m

┃   ┗ 📜 System_Performance_Validation.m

┣ 📂 docs

┃ ┗ 📜 Project_Comprehensive_Report.pdf

┣ 📂 media

┗ 📜 README.md

```

---

## 🛠️ Installation

### Prerequisites

- Python
- MATLAB
- Control System Toolbox

### Python Dependencies

```bash

pip install opencv-python numpy scipy

```

---

## ▶️ Running the System

### 1️⃣ Camera Calibration

```bash

python 1_angular_calibration.py

python 2_focal_calibration.py

```

### 2️⃣ Start Real-Time Tracking

```bash

python tracking_3d_udp.py

```

### 3️⃣ Launch MATLAB Visualization

```matlab

realtime_tracker_plotter

```

### 4️⃣ Validate Control Performance

```matlab

System_Performance_Validation

```

---

## 📈 System Architecture

<div align="center">

```text

Camera → OpenCV Tracking → UDP Transmission → MATLAB Visualization

                                      ↓

                              PID Controller

                                      ↓

                           Ballistic Prediction

                                      ↓

                            Launch Decision

```

</div>

---

## 📄 Technical Documentation

The repository includes a complete engineering report containing:

- Mathematical derivations
- Block diagrams
- Calibration procedures
- Control analysis
- Ballistic modeling
- Performance scorecards

📘 **Full Report:** [`docs/report.pdf`](./docs/Project_Comprehensive_Report.pdf)

---

## 📊 Development Status

<div align="center">

| Module | Status |
|---|---|
| Camera Calibration | ✅ Completed |
| 3D Tracking | ✅ Completed |
| UDP Communication | ✅ Completed |
| MATLAB Visualization | ✅ Completed |
| PID Control | ✅ Completed |
| Ballistic Prediction | ✅ Completed |
| Hardware Integration | 🚧 In Progress |

</div>

---

## 🤝 Contributing

Contributions are welcome.

- ⭐ Star this repository if you find it useful.
- 🍴 Fork the project and submit a pull request.
- 🐛 Report issues to help improve the system.

---

## 📬 Contact & Author

<div align="center">

## Mohammad Reza Afraz

**Undergraduate Electrical Engineering Student**

<br/>

<a href="https://github.com/MohammadrezaAfraz">
  <img src="https://img.shields.io/badge/GitHub-MohammadrezaAfraz-181717?style=for-the-badge&logo=github&logoColor=white"/>
</a>

<br/><br/>

<a href="mailto:afrazm48@gmail.com">
  <img src="https://img.shields.io/badge/Email-afrazm48%40gmail.com-EA4335?style=for-the-badge&logo=gmail&logoColor=white"/>
</a>

<br/><br/>

<a href="https://t.me/MmdReza_Afraz">
  <img src="https://img.shields.io/badge/Telegram-@MmdReza_Afraz-26A5E4?style=for-the-badge&logo=telegram&logoColor=white"/>
</a>

<br/><br/>

<a href="https://instagram.com/afraz.mohammadreza">
  <img src="https://img.shields.io/badge/Instagram-afraz.mohammadreza-E4405F?style=for-the-badge&logo=instagram&logoColor=white"/>
</a>

</div>

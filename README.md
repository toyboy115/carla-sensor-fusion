# Impact of Environmental Conditions on Sensor Fusion (CARLA)

## 📌 Project Overview
[cite_start]This repository contains the official implementation of the research paper: **"The Impact of Environmental Conditions on Real-Time Sensor Fusion Algorithms Performance in Autonomous Vehicles"**, presented at the Scientific Seminar (May 2025)[cite: 1, 3].

[cite_start]The study investigates how adverse weather (specifically dense fog) and geographical settings (urban vs. rural) impact the performance of a **Kalman Filter-based tracking system** in autonomous driving[cite: 100, 101]. [cite_start]All simulations were conducted using the **CARLA Simulator (0.9.13)**[cite: 242].



## 🔬 Research Abstract
[cite_start]Autonomous vehicles must operate reliably in diverse and unpredictable environments[cite: 98]. [cite_start]This project quantifies the degradation of **LiDAR and Camera** sensor fusion performance when transitioning from ideal urban conditions to adverse rural scenarios[cite: 101].

Using a custom **Kalman Filter pipeline**, the system tracks a lead vehicle and evaluates performance using three key industry metrics:
1.  **Object Detection Accuracy (mAP)**
2.  **Tracking Consistency (ID Switches)**
3.  **Localization Error (RMSE)**

## 📊 Key Findings & Results
[cite_start]As detailed in the seminar paper, the transition from Urban Clear weather to Rural Dense Fog resulted in significant performance degradation[cite: 283, 285].

| Metric | Urban Clear (Baseline) | Rural Foggy (Adverse) | Impact |
| :--- | :--- | :--- | :--- |
| **Object Detection (mAP)** | **0.85** | 0.52 | [cite_start]🔻 39% Drop [cite: 281] |
| **Localization Error (RMSE)** | **0.15 m** | 0.48 m | [cite_start]🔺 220% Error Increase [cite: 281] |
| **Tracking Stability (ID Switches)** | **2** | 15 | [cite_start]🔺 650% Instability Increase [cite: 281] |

[cite_start]**Interpretation:** The fog significantly scatters LiDAR point clouds and obscures camera visibility, leading to noisy detections that the standard Kalman Filter struggles to smooth effectively[cite: 298, 300].

## 🛠 Tech Stack
* [cite_start]**Simulator:** CARLA (0.9.13+) [cite: 242]
* [cite_start]**Algorithm:** Linear Kalman Filter (`filterpy`) [cite: 367]
* **Language:** Python 3.x
* [cite_start]**Data Analysis:** NumPy, Scikit-learn (for RMSE calculation) [cite: 362, 369]
* **Sensors Modeled:**
    * [cite_start]**LiDAR:** 32-channel, 50m range, 100k points/sec [cite: 550, 551]
    * [cite_start]**RGB Camera:** 800x600 resolution, 90° FOV [cite: 563, 564, 565]



## 📂 Project Structure
* `main.py`: The core simulation script. [cite_start]It initializes the CARLA world, spawns vehicles, attaches sensors, and runs the Kalman Filter loop[cite: 355].
* `requirements.txt`: List of Python dependencies.
* `The Impact of Environmental Conditions...pdf`: The full scientific paper associated with this code.

## 🚀 How to Run

### 1. Prerequisites
Ensure the [CARLA Simulator](https://carla.org/) is installed and the server is running.
```bash
# Start the CARLA server (in a separate terminal)
./CarlaUE4.sh
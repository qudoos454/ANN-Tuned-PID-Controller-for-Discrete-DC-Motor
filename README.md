# Intelligent Digital Control of DC Motor Using ANN-Tuned PID

![MATLAB](https://img.shields.io/badge/MATLAB-R2020a%2B-orange)
![Simulink](https://img.shields.io/badge/Simulink-Model-blue)
![Toolbox](https://img.shields.io/badge/Control%20System%20%7C%20Deep%20Learning-Toolbox-green)
![Status](https://img.shields.io/badge/Status-Completed-brightgreen)

A complete MATLAB/Simulink pipeline that models a DC motor, designs a classical PID controller, digitizes it, trains a feedforward **Artificial Neural Network (ANN)** to adapt the PID gains (Kp, Ki, Kd) online, and tests the resulting **ANN-tuned PID** controller in a live simulation with disturbance injection.

> **Course:** Digital Control Systems (Semester 7)
> **Institution:** Department of Electronic Engineering, Mehran University of Engineering and Technology (MUET), Jamshoro
> **Submitted to:** Engr. Shahnila Badar

---

## Table of Contents

1. [Overview](#overview)
2. [System Block Diagram](#system-block-diagram)
3. [Project Structure](#project-structure)
4. [Requirements](#requirements)
5. [How to Run](#how-to-run)
6. [Phase 1 – DC Motor Modeling](#phase-1--dc-motor-modeling)
7. [Phase 2 – Classical PID Design](#phase-2--classical-pid-design)
8. [Phase 3 – Digital Control](#phase-3--digital-control)
9. [Phase 4 – ANN Training](#phase-4--ann-training)
10. [Phase 5 – Adaptive ANN-PID Live Control](#phase-5--adaptive-ann-pid-live-control)
11. [Phase 6 – Comparative Analysis](#phase-6--comparative-analysis)
12. [Limitations and Future Work](#limitations-and-future-work)
13. [Team](#team)
14. [References](#references)

---

## Overview

Fixed-gain PID controllers are tuned for one operating point and can perform poorly when the operating conditions or disturbances change. This project replaces the fixed gains with gains predicted in real time by a trained neural network that observes the motor's error signals.

**Objectives**

- Derive and validate the DC motor transfer function from physical parameters.
- Tune a classical PID controller with MATLAB's `pidtune` and evaluate it with `stepinfo`.
- Discretize the plant (ZOH) and the controller (Tustin) and study the effect of sampling time.
- Generate training data and train a `[4 → 15 → 10 → 3]` feedforward ANN with Levenberg-Marquardt.
- Run the ANN-PID controller live with a user-defined reference speed and optional disturbance.
- Compare open-loop, continuous PID, digital PID and ANN-PID.

**Motor parameters**

| Parameter | Symbol | Value |
|---|---|---|
| Armature resistance | Ra | 1.0 Ω |
| Armature inductance | La | 0.5 H |
| Back-EMF constant | Kb | 0.01 V·s/rad |
| Torque constant | Km | 0.01 N·m/A |
| Moment of inertia | J | 0.01 kg·m² |
| Viscous damping | B | 0.1 N·m·s/rad |

Transfer function (voltage → angular speed):

```
G(s) = Km / [(La·s + Ra)(J·s + B) + Km·Kb]
     = 0.01 / (0.005 s² + 0.060 s + 0.1001)
```

---

## System Block Diagram

![System block diagram](images/system_block_diagram.png)

---

## Project Structure

![Folder structure](images/project_folder_structure.png)

```
DC_Motor_ANN_PID/
├── Phase1_DC_Motor_Model/        # Transfer function, open-loop analysis  -> dc_motor_params.mat
├── Phase2_PID_Controller/        # pidtune, closed-loop analysis          -> pid_params.mat
├── Phase3_Digital_Control/       # ZOH + Tustin discretization            -> digital_params.mat
├── Phase4_ANN_Model/             # Data generation + ANN training         -> training_data.mat, trained_ann.mat
├── Phase5_Adaptive_ANN_PID/      # Live demo (live_demo.m) + Simulink model
├── images/                       # Figures used in this README
└── README.md
```

Each phase loads the `.mat` file produced by the previous phase, so **run the phases in order**.

---

## Requirements

- MATLAB (R2020a or newer recommended)
- Control System Toolbox (`tf`, `pidtune`, `c2d`, `feedback`, `stepinfo`)
- Deep Learning Toolbox, formerly Neural Network Toolbox (`feedforwardnet`, `trainlm`)
- Simulink (for the Simulink models)

---

## How to Run

1. Clone the repository:
   ```bash
   git clone https://github.com/<your-username>/DC_Motor_ANN_PID.git
   ```
2. Open the scripts and change `base_path` to the location of the cloned folder, e.g.
   ```matlab
   base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';   % <- change this
   ```
3. Run the phases in order (Phase 1 → Phase 5). Phase 4 has two steps: first generate the training data, then train the ANN.
4. For the live demo, run `live_demo.m` in Phase 5 and enter:
   - target speed (0.1 – 2.0 rad/s)
   - disturbance on/off, its time (1 – 8 s) and strength (1 – 5)
   - simulation duration (5 – 15 s)

---

## Phase 1 – DC Motor Modeling

Builds the transfer function from the physical parameters and analyses the open-loop step response, pole-zero map and Bode plot.

| Step response | Pole-zero map |
|---|---|
| ![Open-loop step](images/phase1_open_loop_step.png) | ![Pole-zero map](images/phase1_pole_zero_map.png) |

![Bode plot](images/phase1_bode_plot.png)

**Simulink model and scope**

| Model | Scope |
|---|---|
| ![Phase 1 Simulink model](images/phase1_simulink_model.png) | ![Phase 1 scope](images/phase1_simulink_scope.png) |

---

## Phase 2 – Classical PID Design

The PID is auto-tuned with `pidtune(G, 'PID')` and the closed loop is formed with `CL = feedback(C_pid * G, 1)`.

![PID gains and performance](images/phase2_pid_gains_console.png)

| Metric | Value |
|---|---|
| Kp | 19.4748 |
| Ki | 53.0041 |
| Kd | 1.5700 |
| Rise time | 0.4604 s |
| Settling time | 1.6039 s |
| Overshoot | 6.39 % |
| Peak value | 1.0639 |

![Open vs closed loop](images/phase2_open_vs_closed_loop.png)

| Closed-loop Bode | Root locus |
|---|---|
| ![Closed-loop Bode](images/phase2_bode_closed_loop.png) | ![Root locus](images/phase2_root_locus.png) |

**Simulink model and scope**

![Phase 2 Simulink model](images/phase2_simulink_model.png)

![Phase 2 scope](images/phase2_simulink_scope.png)

---

## Phase 3 – Digital Control

- Plant discretized with **Zero-Order Hold** at Ts = 0.01 s (100 Hz).
- PID discretized with the **Tustin (bilinear)** method.
- Sampling-rate study for Ts = 0.001, 0.01, 0.05 and 0.1 s.

![Discrete transfer function](images/phase3_discrete_tf_console.png)

```
Gd(z) = (9.61e-05 z + 9.23e-05) / (z² - 1.885 z + 0.8869)
```

![Continuous vs digital PID](images/phase3_continuous_vs_digital.png)

At Ts = 0.01 s the digital PID closely follows the continuous PID. At Ts = 0.1 s the response becomes oscillatory and unstable, which shows why the sampling period must be chosen carefully.

![Effect of sampling time](images/phase3_sampling_rate_effect.png)

**Simulink model and scope**

![Phase 3 Simulink model](images/phase3_simulink_model.png)

![Phase 3 scope](images/phase3_simulink_scope.png)

---

## Phase 4 – ANN Training

### Training data

- 20 reference speeds (0.1 to 2.0 rad/s), 501 samples each → **10,020 samples**
- Inputs: `[error, d_error/dt, ∫error, reference speed]`
- Targets: adaptive gains with `tanh` scaling around the tuned PID gains

```matlab
kp_adj = Kp * (1 + 0.3 * tanh(error));
ki_adj = Ki * (1 + 0.1 * tanh(int_error));
kd_adj = Kd * (1 + 0.2 * tanh(d_error));
```

Inputs and outputs are z-score normalized before training.

![Training data](images/phase4_training_data.png)

### Network

| Item | Setting |
|---|---|
| Architecture | 4 → 15 → 10 → 3 |
| Hidden activations | `tansig` |
| Output activation | `purelin` |
| Algorithm | Levenberg-Marquardt (`trainlm`) |
| Loss | MSE |
| Data split | 70 % train / 15 % validation / 15 % test |
| Max epochs / max_fail | 1000 / 10 |

Training stopped at epoch 57 with a best validation MSE of about 8.6e-06.

![Training performance](images/phase4_training_performance.png)

![ANN prediction vs actual](images/phase4_prediction_vs_actual.png)

---

## Phase 5 – Adaptive ANN-PID Live Control

At every step (Ts = 0.01 s) the controller:

1. computes `error`, `d_error` and `∫error`,
2. normalizes the vector and feeds it to the ANN to get `Kp, Ki, Kd`,
3. computes `u = Kp·e + Ki·∫e + Kd·(de/dt)`, clamped to ±24 V,
4. applies `u` to the state-space motor model (Euler integration).

A disturbance can be injected as a voltage offset for 1 s. Four live plots (speed, adaptive gains, control voltage, error) update every 50 steps.

**Example run:** target 0.48 rad/s, disturbance at t = 4 s with strength 3, duration 6 s.

| Console input | Live plots |
|---|---|
| ![Live demo console](images/phase5_live_demo_console.png) | ![Live demo plots](images/phase5_live_demo_plots.png) |

### Simulink version

The Simulink model wraps the ANN in a Level-2 MATLAB S-Function (`ann_pid_sfunc`) with a slider gain for changing the reference speed while the simulation is running.

![Phase 5 Simulink model](images/phase5_simulink_model.png)

| Reference = 1.0 rad/s | Reference changed to 1.79 rad/s |
|---|---|
| ![Slider 1 rad/s](images/phase5_simulink_slider_1rads.png) | ![Slider 1.79 rad/s](images/phase5_simulink_slider_1p79rads.png) |

---

## Phase 6 – Comparative Analysis

Four strategies are compared under the same conditions (reference = 1 rad/s): open-loop, continuous PID, digital PID and ANN-PID.

| Strategy | Observation |
|---|---|
| Open loop | Slow response (about 3.5 s to settle), no feedback correction, no disturbance rejection |
| Continuous PID | Rise time 0.46 s, overshoot 6.39 %, settling 1.60 s (measured, Phase 2) |
| Digital PID (Ts = 0.01 s) | Matches the continuous PID closely (Phase 3) |
| ANN-PID | Adapts Kp, Ki, Kd online and reacts to disturbances (Phase 5) |

> Run the Phase 6 comparison script and update this table with your final measured numbers for ANN-PID.

---

## Limitations and Future Work

- The ANN is trained on **synthetic target gains** generated from a fixed formula around the auto-tuned PID, so it learns that gain-scheduling rule rather than a truly optimal one. The gains vary only slightly around the baseline.
- Training reference speeds are limited to 0.1 – 2.0 rad/s.
- Results are from simulation only; no hardware validation yet.
- Possible next steps: train on gains obtained from an optimizer (e.g. PSO / genetic algorithm / reinforcement learning), add measurement noise and load-torque variations, and deploy on a microcontroller with a real motor and encoder.

---

## Team

| Name | Roll No. |
|---|---|
| Abdul Qudoos ([LinkedIn](https://www.linkedin.com/in/abdul-qudoos-shaikh-a1b11b27a/)) | 22ES052 |
| Bashir Ahmed | 22ES058 |
| Abdul Qadeer | 22ES078 |

**Supervisor:** Engr. Shahnila Badar, Department of Electronic Engineering, MUET Jamshoro

---

## References

1. Y. V. P. Kumar, D. J. Pradeep, M. K. Chakravarthi and G. P. Reddy, "Deep learning-based PID controller tuning for effective speed control of DC shunt motors," in *Proc. IEEE Open Conf. Electr., Electron. Inf. Sci. (eStream)*, Vilnius, Lithuania, Apr. 2025, pp. 1–6. doi: 10.1109/eStream66938.2025.11016876
2. A. G. Alhealy, "Performance enhancing speed control of a DC motor based on an artificial neural network," *J. Eng. Sci. Appl.*, vol. 57, no. 5, pp. 1489–1495, Oct. 2024. doi: 10.18280/jesa.570524

---

## License

This project was developed for academic purposes at MUET Jamshoro. Add a license of your choice (e.g. MIT) before publishing.

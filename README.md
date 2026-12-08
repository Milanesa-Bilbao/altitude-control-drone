# altitude-control-drone
This work presents the dynamic model of a specific drone, the discretization of the proposed controllers, and the implementation of a Kalman filter to observe two variables.
# MSP DRON — Altitude Control & Discrete Kalman Observer

Modeling, discretization, cascade control, and discrete Kalman state estimation for altitude control (climb/descent around *hover*) of an **X**-configuration quadcopter (`m = 0.953 kg`, `SOC = 60%`, `PWM_hover = 1288.59 µs`, saturation `±100 µs`).

## Project Stages

1. **Stage 1 — Modeling, Linearization & ZOH Discretization:** 22-state nonlinear model (currents and speeds of 4 motors, 3S 1RC LiPo battery, position, velocity, attitude, and angular rates), linearization around *hover*, collective channel analysis (`ΔPWM -> ΔT`), and exact zero-order hold discretization (`T = 5 ms` for the collective channel).
2. **Stage 2 — Cascade Control & Time-Domain Comparison:** Inner rotor-speed loop (`PI`) and outer altitude loop (`PD` with derivative filter) running at `T = 0.01 s` (`100 Hz`). Comparison across **continuous-time control**, **Tustin approximation**, and **direct discrete-time design**, evaluated on the linear plant, the 22-state nonlinear plant, a mass increase (`+15%`), and a transport delay (`5 ms`).
3. **Stage 3 — Discrete Kalman Filter Observer:** Discrete estimator (`T_s = 0.01 s`) for incremental altitude and vertical velocity using noisy barometric measurements (BMP280) and collective rotor speed, validated in closed loop with the cascade controller under sensor noise, vertical disturbances, and mass variation.

## How to Run the Code

Requirements: **MATLAB** and **Simulink** (with *Control System Toolbox* for linear and discrete system analysis/design).

1. Open **MATLAB** and set the **Current Folder** to the project directory (or the corresponding stage folder) containing the `.m` scripts and `.slx` models.
2. Run the **initialization scripts** for the corresponding stage first to load parameters, operating point, and matrices into the *Workspace* (for instance, the linear and nonlinear initialization scripts from Stage 1).
3. Run the **main simulation/analysis scripts** in MATLAB to generate comparisons and `.mat` files, or open the **`.slx` models in Simulink** and click **Run** (making sure the initialization variables are loaded first).

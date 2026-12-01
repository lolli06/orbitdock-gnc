# OrbitDock GNC — Mathematical & Flight-Software Design Specification

**Author:** Lorenzo Cabiddu ([GitHub](https://github.com/lolli06) · [LinkedIn](https://www.linkedin.com/in/lorenzocabiddu)) · **Copyright © 2026 All Rights Reserved**

## 1. Reference Frame & Relative Translational Dynamics (`src/gnc/cwDynamics.ts`)

All rendezvous and proximity operations (RPOD) are formulated in the Target-centered **LVLH (Local Vertical Local Horizontal)** frame at LEO altitude $h = 420\text{ km}$ ($n = \sqrt{\mu_E / a^3} \approx 1.127 \times 10^{-3}\text{ rad/s}$):

- $x$: Radial (`R-bar`, positive outward from Earth center)
- $y$: Along-track (`V-bar`, positive along Target orbital velocity)
- $z$: Cross-track (`H-bar`, positive along orbital angular momentum)

The onboard GNC internal model uses the linearized **Clohessy–Wiltshire (Hill)** equations:

$$\ddot{x} = 3n^2 x + 2n\dot{y} + u_x, \qquad \ddot{y} = -2n\dot{x} + u_y, \qquad \ddot{z} = -n^2 z + u_z$$

To verify robustness against real-world **model mismatch**, the true physics plant adds three nonlinear perturbation accelerations integrated via **RK4**:
1. Exact inverse-square 2-body gravity residual beyond the linear CW expansion.
2. Differential **$J_2$ Earth oblateness** gravity gradient ($i = 51.6^\circ$, $J_2 = 1.08263 \times 10^{-3}$).
3. Differential **atmospheric drag** along `-V-bar` ($\rho_{420\text{ km}} = 3.8 \times 10^{-12}\text{ kg/m}^3$, $\Delta(C_D A / m) = 0.008\text{ m}^2/\text{kg}$).

---

## 2. 6-DOF Attitude Dynamics & MEKF Sensor Fusion (`src/gnc/attitude6dof.ts`, `src/gnc/mekf.ts`)

Rigid-body rotational kinematics and dynamics are propagated with unit quaternions $\mathbf{q} = [q_w, q_x, q_y, q_z]^T$ and Euler's equations:

$$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix}0 \\ \boldsymbol{\omega}\end{bmatrix}, \qquad J\dot{\boldsymbol{\omega}} = \boldsymbol{\tau} - \boldsymbol{\omega} \times (J\boldsymbol{\omega})$$

Onboard attitude estimation uses a **6-state Multiplicative Extended Kalman Filter (MEKF)** with error state $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^T, \delta\mathbf{b}_g^T]^T$:
- **Predict:** integrates bias-corrected gyroscope rates ($\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_{\text{meas}} - \hat{\mathbf{b}}_g$).
- **Update:** fuses noisy Star Tracker quaternions ($\sigma_{st} = 0.22^\circ$) via multiplicative innovation $\delta\boldsymbol{\theta} = 2\,\text{sign}(\delta q_w)\,\delta\mathbf{q}_v$ to estimate both attitude and unknown 3-axis gyro bias online.

The closed-loop **Quaternion PD + Gyroscopic Decoupling** controller drives the Chaser to match both attitude and spin rate of a tumbling Target ($4.5^\circ/\text{s}$) prior to soft capture:

$$\boldsymbol{\tau} = -K_p\,\text{sign}(q_{e,w})\,\mathbf{q}_{e,v} - K_d(\hat{\boldsymbol{\omega}} - \boldsymbol{\omega}_{\text{target}}) + \hat{\boldsymbol{\omega}} \times (J\hat{\boldsymbol{\omega}})$$

---

## 3. Dual Optimal Control & Safety Constraints (`src/gnc/lqrController.ts`, `src/gnc/mpcController.ts`)

- **CARE-LQR:** solves the Continuous-time Algebraic Riccati Equation $A^T P + PA - PBR^{-1}B^T P + Q = 0$ numerically to obtain $K = R^{-1}B^T P$, paired with a braking-distance glideslope velocity limiter to prevent saturation windup.
- **Constrained Receding-Horizon MPC:** solves a 12-step ($18\text{ s}$) discrete-time QP via adjoint Projected Gradient Descent with exact box thrust saturation ($\|\mathbf{u}_k\|_\infty \le u_{\max}$) and Keep-Out Sphere (KOS) barrier penalties along the predicted horizon.
- **Safety Geometry:** enforces a **25 m Keep-Out Sphere** around the Target, permitting entry only inside the **$\pm 15^\circ$ `-V-bar` Docking Approach Cone**.

---

## 4. Fault-Tolerant 12-Thruster PWM RCS Allocation (`src/gnc/thrusterBank.ts`)

Commanded 3-axis acceleration is quantized (5% PWM resolution + Minimum Impulse Bit deadband) and allocated across **12 redundant thrusters** (2 nozzles per $\pm X, \pm Y, \pm Z$ axis). Under single-nozzle failure (e.g., `-Y1` braking thruster failure), demand is automatically reallocated to the surviving redundant nozzle (`-Y2`, 65% nominal authority), maintaining safe soft-capture docking.

---

## 5. Verification & Acceptance Criteria (`src/gnc/rpod.test.ts`)

| Verification Test | Requirement | Verified Result |
| :--- | :--- | :--- |
| RK4 vs Analytical CW STM | Position error `< 1e-6 m` over half orbit | Pass |
| Nominal + Fly-Around + High-Noise + Tumbling | `DOCKED`, `KOS violations = 0`, `err < 0.25 m`, `v < 0.10 m/s` | Pass |
| Translational Kalman Filter | Position RMSE `< 0.7x` raw LiDAR noise | Pass |
| 8 s LiDAR Blackout (Dead Reckoning) | Covariance grows & recovers, `KOS = 0`, `DOCKED` | Pass |
| 6-State MEKF Attitude & Gyro Bias | Bias error reduced & attitude error `< 1.0°` | Pass |
| Single-Thruster Failure (`-Y1` Failed) | Automatic reallocation, `KOS = 0`, `DOCKED` | Pass |
| Constrained MPC + Nonlinear $J_2$/Drag | `DOCKED`, `KOS = 0`, 18 s horizon generated | Pass |
| 30-Run Monte Carlo Campaign | `100%` docking success, `0` KOS violations | Pass |

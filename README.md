# OrbitDock GNC — 6-DOF Autonomous RPOD Flight-Software Simulator

Interactive 3D Guidance, Navigation & Control (GNC) simulator for autonomous 6-DOF spacecraft Rendezvous, Proximity Operations & Docking (RPOD) in Low Earth Orbit (LEO 420 km), built in TypeScript + Three.js with automated Vitest verification.

## Flight-Software Architecture

- **Translational Dynamics & Nonlinear Perturbations (`src/gnc/cwDynamics.ts`)**:
  - Clohessy–Wiltshire (Hill) relative dynamics in the Target LVLH frame (`R-bar`, `V-bar`, `H-bar`), integrated via RK4 and validated against the exact analytical State Transition Matrix (`< 1e-6 m` error over half an orbit).
  - Toggleable **Nonlinear Orbital Plant** adding exact 2-body gravity residual, differential **$J_2$ Earth oblateness** gravity gradient, and **differential atmospheric drag** at 420 km to test real-world model-mismatch robustness.
- **6-DOF Rigid-Body Attitude Dynamics (`src/gnc/attitude6dof.ts`)**:
  - Unit quaternion kinematics ($\dot{\mathbf{q}} = \frac{1}{2}\mathbf{q}\otimes[0,\boldsymbol{\omega}]$) + Euler's rigid-body equations ($J\dot{\boldsymbol{\omega}} = \boldsymbol{\tau} - \boldsymbol{\omega}\times J\boldsymbol{\omega}$) integrated via RK4.
  - Quaternion PD attitude controller with gyroscopic decoupling to synchronize Chaser roll/pointing with a **tumbling Target (4.5°/s)** before soft capture.
- **Dual Optimal Control Laws (`src/gnc/lqrController.ts`, `src/gnc/mpcController.ts`)**:
  - **CARE-LQR**: Numerical Continuous-time Algebraic Riccati Equation solver with anti-windup glideslope velocity limiting.
  - **Constrained Receding-Horizon MPC**: 12-step (18-second) lookahead QP solved via adjoint Projected Gradient Descent with exact box thrust saturation (`|u| <= u_max`), KOS barriers, and live 3D predicted horizon visualization.
- **Relative Navigation & Fault Tolerance (`src/gnc/kalmanFilter.ts`, `src/gnc/scenarios.ts`)**:
  - 6-state Linear Kalman Filter with range-dependent LiDAR noise and **8-second LiDAR Blackout** fault injection (dead-reckoning covariance growth & recovery).
- **Monte Carlo Statistical Verification (`src/gnc/monteCarlo.ts`)**:
  - In-browser **50-run Monte Carlo campaign** perturbing initial state, mass (±8%), thruster efficiency (±7%), and injecting mid-course LiDAR blackouts, rendered with a 2D **Bullseye Docking Dispersion** plot.

## Verification Suite (12/12 Tests)

```bash
npm test
npm run build
npm run dev
```

Full mathematical specification: [`docs/GNC_DESIGN.md`](docs/GNC_DESIGN.md).

## Copyright & License

**Copyright © 2026 Lorenzo Cabiddu ([GitHub](https://github.com/lolli06) · [LinkedIn](https://www.linkedin.com/in/lorenzocabiddu)). All Rights Reserved.**

This repository is published for portfolio review and technical evaluation only. Copying, redistributing, modifying, or using this code commercially without explicit written permission is prohibited. See [`LICENSE`](LICENSE) for details.

/**
 * Constrained Receding-Horizon Model Predictive Controller (MPC)
 * for Autonomous Spacecraft RPOD in the LVLH Frame.
 *
 * Solves a finite-horizon discrete-time Quadratic Program (QP) at every step
 * via Projected Gradient Descent (adjoint backpropagation over N = 12 steps,
 * dt_mpc = 1.5 s => 18 s lookahead) subject to:
 *  - Exact box thrust saturation: |u_k| <= u_max
 *  - Smooth Approach Cone & Keep-Out Sphere safety barriers along the horizon
 *  - Terminal glideslope velocity shaping for soft docking
 */

import {
  DOCKING_PORT_Y_M,
  isInsideApproachCone,
  KEEP_OUT_SPHERE_RADIUS_M,
  N_LEO,
  rk4CwStep,
  State6,
  Vec3
} from './cwDynamics';
import { GuidanceOutput, LqrWeights, RpodPhase } from './lqrController';

const MPC_HORIZON = 12;
const MPC_DT = 1.5; // 18-second receding prediction horizon

export interface MpcOutput extends GuidanceOutput {
  /** Predicted 3D positions along the 18-second receding horizon [m] */
  predictedHorizon: Vec3[];
}

/**
 * Solves the receding-horizon constrained MPC problem and returns both the
 * optimal first control action u_0 and the predicted future trajectory.
 */
export function computeMpcControl(
  estState: State6,
  weights: LqrWeights,
  prevPhase: RpodPhase,
  n: number = N_LEO
): MpcOutput {
  const [x, y, z] = estState;

  if (prevPhase === 'DOCKED') {
    return {
      phase: 'DOCKED',
      controlAccel: [0, 0, 0],
      waypoint: [0, DOCKING_PORT_Y_M, 0],
      kosAvoidanceActive: false,
      predictedHorizon: [[x, y, z]]
    };
  }

  const radialOffset = Math.hypot(x, z);
  const inCone = isInsideApproachCone(x, y, z, -3.5);
  const targetDist = Math.hypot(x, y, z);

  // Determine guidance phase & target waypoint
  let phase: RpodPhase = prevPhase;
  let waypoint: Vec3 = [0, DOCKING_PORT_Y_M, 0];

  if (y > -34 && !inCone) {
    phase = 'FLYAROUND';
    const safeR = KEEP_OUT_SPHERE_RADIUS_M + 18;
    const signX = x >= -2 ? 1 : -1;
    waypoint = y > 5 ? [signX * safeR, -12, 0] : [signX * (safeR * 0.65), -56, 0];
  } else if (!inCone || (y < -42 && radialOffset > 2.5)) {
    phase = 'CORRIDOR_ENTRY';
    waypoint = [0, Math.min(-46, y + 6), 0];
  } else {
    phase = 'FINAL_APPROACH';
    waypoint = [0, DOCKING_PORT_Y_M, 0];
  }

  const uMax = weights.maxThrustMs2;
  // Kinematically consistent receding-horizon reference trajectory (xRef_k, vRef_k)
  const xRefs: Vec3[] = new Array(MPC_HORIZON + 1);
  const vRefs: Vec3[] = new Array(MPC_HORIZON + 1);
  xRefs[0] = [x, y, z];
  vRefs[0] = [0, 0, 0];

  const maxCruise = phase === 'FINAL_APPROACH' ? 0.95 : 1.55;
  for (let k = 1; k <= MPC_HORIZON; k++) {
    const prev = xRefs[k - 1];
    const rx = waypoint[0] - prev[0];
    const ry = waypoint[1] - prev[1];
    const rz = waypoint[2] - prev[2];
    const d = Math.hypot(rx, ry, rz);

    if (d <= 2.5 && phase === 'FINAL_APPROACH') {
      xRefs[k] = [...waypoint];
      vRefs[k] = [0, 0, 0];
    } else if (d <= 0.15) {
      xRefs[k] = [...waypoint];
      vRefs[k] = [0, 0, 0];
    } else {
      const vBrake = Math.sqrt(2 * 0.24 * uMax * d);
      const vGlide = phase === 'FINAL_APPROACH' ? 0.055 * d : 0.085 * d;
      const vT = Math.min(maxCruise, vBrake, vGlide);
      const stepDist = Math.min(d, vT * MPC_DT);
      xRefs[k] = [
        prev[0] + (rx / d) * stepDist,
        prev[1] + (ry / d) * stepDist,
        prev[2] + (rz / d) * stepDist
      ];
      vRefs[k] =
        stepDist >= d * 0.98
          ? [0, 0, 0]
          : [(rx / d) * vT, (ry / d) * vT, (rz / d) * vT];
    }
  }

  // Stage cost weights scaled from selected profile
  const wPos = phase === 'FINAL_APPROACH' ? 0.12 : 0.06;
  const wLat = 0.18;
  const wVel = 1.5;
  const wCtrl = weights.rCtrl * 0.45;
  const kosGuardR = KEEP_OUT_SPHERE_RADIUS_M + 8.5;

  const clampU = (v: number) => Math.max(-uMax, Math.min(uMax, v));

  // Warm-start full horizon U[0..N-1] with feasible stabilizing feedback
  const U: Vec3[] = new Array(MPC_HORIZON);
  const X: State6[] = new Array(MPC_HORIZON + 1);
  X[0] = [...estState];
  for (let k = 0; k < MPC_HORIZON; k++) {
    const sk = X[k];
    const exk = sk[0] - xRefs[k + 1][0];
    const eyk = sk[1] - xRefs[k + 1][1];
    const ezk = sk[2] - xRefs[k + 1][2];
    const dNorm = Math.hypot(exk, eyk, ezk);
    const sc = dNorm > 6.0 ? 6.0 / dNorm : 1.0;
    U[k] = [
      clampU(-0.055 * exk * sc - 0.42 * (sk[3] - vRefs[k + 1][0])),
      clampU(-0.055 * eyk * sc - 0.42 * (sk[4] - vRefs[k + 1][1])),
      clampU(-0.055 * ezk * sc - 0.42 * (sk[5] - vRefs[k + 1][2]))
    ];
    X[k + 1] = rk4CwStep(sk, U[k], MPC_DT, n);
  }

  // Normalized Projected Gradient Descent (exact box projection |u| <= uMax)
  const iters = 10;
  let kosAvoidanceActive = !inCone && targetDist < kosGuardR;

  for (let iter = 0; iter < iters; iter++) {
    const alpha = 0.018 / (1 + 0.3 * iter);

    // Forward rollout
    for (let k = 0; k < MPC_HORIZON; k++) {
      X[k + 1] = rk4CwStep(X[k], U[k], MPC_DT, n);
    }

    // Backward adjoint pass (lambda_k = dJ / dx_k)
    const lam: State6 = [0, 0, 0, 0, 0, 0];

    for (let k = MPC_HORIZON; k >= 1; k--) {
      const s = X[k];
      const termMult = k === MPC_HORIZON ? 2.2 : 1.0;

      const dx = s[0] - xRefs[k][0];
      const dy = s[1] - xRefs[k][1];
      const dz = s[2] - xRefs[k][2];
      const dNorm = Math.hypot(dx, dy, dz);
      const scale = dNorm > 6.0 ? 6.0 / dNorm : 1.0;

      let gx = 2 * termMult * wLat * dx * scale;
      let gy = 2 * termMult * wPos * dy * scale;
      let gz = 2 * termMult * wLat * dz * scale;

      const gvx = 2 * termMult * wVel * (s[3] - vRefs[k][0]);
      const gvy = 2 * termMult * wVel * (s[4] - vRefs[k][1]);
      const gvz = 2 * termMult * wVel * (s[5] - vRefs[k][2]);

      // Smooth KOS repulsive barrier gradient along predicted horizon
      const rOrig = Math.hypot(s[0], s[1], s[2]);
      if (!isInsideApproachCone(s[0], s[1], s[2], -2.5) && rOrig < kosGuardR && rOrig > 0.5) {
        kosAvoidanceActive = true;
        const pen = kosGuardR - rOrig;
        const barrier = (-2.4 * pen) / rOrig;
        gx += barrier * s[0];
        gy += barrier * s[1];
        gz += barrier * s[2];
      }

      lam[0] += gx;
      lam[1] += gy;
      lam[2] += gz;
      lam[3] += gvx;
      lam[4] += gvy;
      lam[5] += gvz;

      // Control gradient dJ/du_{k-1} = 2 * wCtrl * u + B_d^T * lam
      const u = U[k - 1];
      const halfDt2 = 0.5 * MPC_DT * MPC_DT;
      const gux = 2 * wCtrl * u[0] + halfDt2 * lam[0] + MPC_DT * lam[3];
      const guy = 2 * wCtrl * u[1] + halfDt2 * lam[1] + MPC_DT * lam[4];
      const guz = 2 * wCtrl * u[2] + halfDt2 * lam[2] + MPC_DT * lam[5];
      const gNorm = Math.hypot(gux, guy, guz) + 1e-6;
      const step = Math.min(alpha, 0.0005 * gNorm) / gNorm;

      // Projected gradient update (exact box constraint |u| <= uMax)
      U[k - 1] = [
        clampU(u[0] - step * gux),
        clampU(u[1] - step * guy),
        clampU(u[2] - step * guz)
      ];

      // Propagate adjoint backward: lam_{k-1} = Phi^T * lam_k
      const l0 = lam[0];
      const l1 = lam[1];
      const l2 = lam[2];
      const l3 = lam[3];
      const l4 = lam[4];
      const l5 = lam[5];
      lam[0] = l0 + 3 * n * n * MPC_DT * l3;
      lam[1] = l1;
      lam[2] = l2 - n * n * MPC_DT * l5;
      lam[3] = l3 + MPC_DT * l0 - 2 * n * MPC_DT * l4;
      lam[4] = l4 + MPC_DT * l1 + 2 * n * MPC_DT * l3;
      lam[5] = l5 + MPC_DT * l2;
    }
  }

  // Final forward rollout to extract the 18-second predicted 3D horizon
  const predictedHorizon: Vec3[] = [[estState[0], estState[1], estState[2]]];
  let sCur: State6 = [...estState];
  for (let k = 0; k < MPC_HORIZON; k++) {
    sCur = rk4CwStep(sCur, U[k], MPC_DT, n);
    predictedHorizon.push([sCur[0], sCur[1], sCur[2]]);
  }

  let [ux, uy, uz] = U[0];
  // Terminal overdamped braking near docking collar
  if (phase === 'FINAL_APPROACH' && y > DOCKING_PORT_Y_M - 8.0 && estState[4] > 0.08) {
    uy = clampU(uy - 0.2 * estState[4]);
  }

  return {
    phase,
    controlAccel: [ux, uy, uz],
    waypoint,
    kosAvoidanceActive,
    predictedHorizon
  };
}

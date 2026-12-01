/**
 * 6-DOF Rigid-Body Attitude Dynamics (Quaternions + Euler's Equations)
 * and Quaternion Feedback Attitude Controller (Reaction Wheels / RCS).
 *
 * Quaternion convention: q = [qw, qx, qy, qz] (scalar-first, unit norm),
 * representing rotation from LVLH frame to Body frame.
 */

import { Vec3 } from './cwDynamics';

export type Quat = [number, number, number, number]; // [w, x, y, z]

export interface AttitudeState {
  q: Quat;      // unit quaternion (LVLH -> Body)
  omega: Vec3;  // angular velocity in body frame [rad/s]
}

export interface InertiaDiag {
  jx: number;
  jy: number;
  jz: number;
}

export const CHASER_INERTIA: InertiaDiag = {
  jx: 180,
  jy: 220,
  jz: 200
};

export const MAX_TORQUE_NM = 2.5; // Reaction wheels + RCS attitude authority

export function quatNormalize(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function quatConjugate(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatMultiply(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw
  ];
}

export function quatFromAxisAngle(axis: Vec3, angleRad: number): Quat {
  const len = Math.hypot(axis[0], axis[1], axis[2]) || 1;
  const half = 0.5 * angleRad;
  const s = Math.sin(half) / len;
  return quatNormalize([Math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s]);
}

/**
 * Angular error [deg] between two unit quaternions q1 and q2.
 */
export function quatAngleErrorDeg(q1: Quat, q2: Quat): number {
  const qe = quatMultiply(quatConjugate(q2), q1);
  const w = Math.min(1, Math.abs(qe[0]));
  return (2 * Math.acos(w) * 180) / Math.PI;
}

/**
 * Evaluates quaternion kinematics q_dot = 0.5 * q (x) [0, omega]
 * and Euler's rigid-body equation J * omega_dot = tau - omega x (J * omega).
 */
function attitudeDerivatives(
  state: AttitudeState,
  torque: Vec3,
  J: InertiaDiag
): { dq: Quat; dOmega: Vec3 } {
  const { q, omega } = state;
  const [wx, wy, wz] = omega;

  const qOmega: Quat = [0, wx, wy, wz];
  const prod = quatMultiply(q, qOmega);
  const dq: Quat = [0.5 * prod[0], 0.5 * prod[1], 0.5 * prod[2], 0.5 * prod[3]];

  // Euler's equation: J * dw/dt = tau - w x (J * w)
  const jwx = J.jx * wx;
  const jwy = J.jy * wy;
  const jwz = J.jz * wz;

  const crossX = wy * jwz - wz * jwy;
  const crossY = wz * jwx - wx * jwz;
  const crossZ = wx * jwy - wy * jwx;

  const dOmega: Vec3 = [
    (torque[0] - crossX) / J.jx,
    (torque[1] - crossY) / J.jy,
    (torque[2] - crossZ) / J.jz
  ];

  return { dq, dOmega };
}

/**
 * RK4 integration step for 6-DOF rigid-body attitude (quaternions + Euler equations).
 */
export function rk4AttitudeStep(
  state: AttitudeState,
  torque: Vec3,
  dt: number,
  J: InertiaDiag = CHASER_INERTIA
): AttitudeState {
  const addState = (
    base: AttitudeState,
    deriv: { dq: Quat; dOmega: Vec3 },
    scale: number
  ): AttitudeState => ({
    q: [
      base.q[0] + scale * deriv.dq[0],
      base.q[1] + scale * deriv.dq[1],
      base.q[2] + scale * deriv.dq[2],
      base.q[3] + scale * deriv.dq[3]
    ],
    omega: [
      base.omega[0] + scale * deriv.dOmega[0],
      base.omega[1] + scale * deriv.dOmega[1],
      base.omega[2] + scale * deriv.dOmega[2]
    ]
  });

  const k1 = attitudeDerivatives(state, torque, J);
  const k2 = attitudeDerivatives(addState(state, k1, 0.5 * dt), torque, J);
  const k3 = attitudeDerivatives(addState(state, k2, 0.5 * dt), torque, J);
  const k4 = attitudeDerivatives(addState(state, k3, dt), torque, J);

  const nextQ: Quat = quatNormalize([
    state.q[0] + (dt / 6) * (k1.dq[0] + 2 * k2.dq[0] + 2 * k3.dq[0] + k4.dq[0]),
    state.q[1] + (dt / 6) * (k1.dq[1] + 2 * k2.dq[1] + 2 * k3.dq[1] + k4.dq[1]),
    state.q[2] + (dt / 6) * (k1.dq[2] + 2 * k2.dq[2] + 2 * k3.dq[2] + k4.dq[2]),
    state.q[3] + (dt / 6) * (k1.dq[3] + 2 * k2.dq[3] + 2 * k3.dq[3] + k4.dq[3])
  ]);

  const nextOmega: Vec3 = [
    state.omega[0] + (dt / 6) * (k1.dOmega[0] + 2 * k2.dOmega[0] + 2 * k3.dOmega[0] + k4.dOmega[0]),
    state.omega[1] + (dt / 6) * (k1.dOmega[1] + 2 * k2.dOmega[1] + 2 * k3.dOmega[1] + k4.dOmega[1]),
    state.omega[2] + (dt / 6) * (k1.dOmega[2] + 2 * k2.dOmega[2] + 2 * k3.dOmega[2] + k4.dOmega[2])
  ];

  return { q: nextQ, omega: nextOmega };
}

/**
 * Nonlinear Quaternion PD + Gyroscopic Feedforward Attitude Controller:
 *   tau = -Kp * sign(qe_w) * qe_v - Kd * (omega - omega_des) + omega x (J * omega)
 * Synchronizes Chaser attitude & spin rate with Target docking collar.
 */
export function computeAttitudeControl(
  chaser: AttitudeState,
  targetDes: AttitudeState,
  J: InertiaDiag = CHASER_INERTIA,
  maxTorqueNm: number = MAX_TORQUE_NM
): Vec3 {
  const qe = quatMultiply(quatConjugate(targetDes.q), chaser.q);
  const s = qe[0] >= 0 ? 1 : -1;

  const kp = 14.0;
  const kd = 48.0;

  const [wx, wy, wz] = chaser.omega;
  const jwx = J.jx * wx;
  const jwy = J.jy * wy;
  const jwz = J.jz * wz;

  // Gyroscopic decoupling feedforward
  const gyroX = wy * jwz - wz * jwy;
  const gyroY = wz * jwx - wx * jwz;
  const gyroZ = wx * jwy - wy * jwx;

  const tx = -kp * s * qe[1] - kd * (wx - targetDes.omega[0]) + gyroX;
  const ty = -kp * s * qe[2] - kd * (wy - targetDes.omega[1]) + gyroY;
  const tz = -kp * s * qe[3] - kd * (wz - targetDes.omega[2]) + gyroZ;

  const clamp = (v: number) => Math.max(-maxTorqueNm, Math.min(maxTorqueNm, v));
  return [clamp(tx), clamp(ty), clamp(tz)];
}

/**
 * 6-State Multiplicative Extended Kalman Filter (MEKF) for 6-DOF Attitude Estimation.
 *
 * Error state vector: delta_x = [delta_theta (3), delta_bias (3)]^T
 *  - Estimates Chaser unit quaternion q_hat and 3-axis gyroscope bias b_hat [rad/s]
 *  - Fuses noisy Gyroscope angular-rate measurements (with constant/drifting bias)
 *    and noisy Star Tracker quaternion measurements.
 */

import {
  quatAngleErrorDeg,
  quatConjugate,
  quatFromAxisAngle,
  quatMultiply,
  quatNormalize,
  Quat
} from './attitude6dof';
import { Vec3 } from './cwDynamics';
import { SeededGaussian } from './kalmanFilter';

export interface AttitudeSensorConfig {
  enabled: boolean;
  starTrackerSigmaRad: number; // ~0.2 deg = 0.0035 rad
  gyroNoiseSigmaRadS: number;  // ~0.04 deg/s = 0.0007 rad/s
  trueGyroBiasRadS: Vec3;      // Unknown bias estimated online by MEKF
}

export const DEFAULT_ATTITUDE_SENSORS: AttitudeSensorConfig = {
  enabled: true,
  starTrackerSigmaRad: (0.22 * Math.PI) / 180,
  gyroNoiseSigmaRadS: (0.04 * Math.PI) / 180,
  trueGyroBiasRadS: [
    (0.35 * Math.PI) / 180,
    (-0.28 * Math.PI) / 180,
    (0.22 * Math.PI) / 180
  ]
};

export class AttitudeMEKF {
  public qHat: Quat;
  public biasHat: Vec3;
  public omegaHat: Vec3;
  /** 6x6 error-state covariance P = diag/coupled([theta(3), bias(3)]) */
  public P: number[][];

  constructor(initialQ: Quat) {
    this.qHat = quatNormalize([...initialQ]);
    this.biasHat = [0, 0, 0]; // Starts with zero knowledge of true gyro bias
    this.omegaHat = [0, 0, 0];
    this.P = Array.from({ length: 6 }, (_, i) =>
      Array.from({ length: 6 }, (_, j) => (i === j ? (i < 3 ? 1e-2 : 2e-4) : 0))
    );
  }

  /**
   * Simulates noisy Gyroscope + Star Tracker sensors from true attitude state.
   */
  public static sampleSensors(
    trueQ: Quat,
    trueOmega: Vec3,
    cfg: AttitudeSensorConfig,
    rng: SeededGaussian
  ): { omegaMeas: Vec3; qMeas: Quat } {
    if (!cfg.enabled) {
      return { omegaMeas: [...trueOmega], qMeas: [...trueQ] };
    }

    const omegaMeas: Vec3 = [
      trueOmega[0] + cfg.trueGyroBiasRadS[0] + rng.nextGaussian() * cfg.gyroNoiseSigmaRadS,
      trueOmega[1] + cfg.trueGyroBiasRadS[1] + rng.nextGaussian() * cfg.gyroNoiseSigmaRadS,
      trueOmega[2] + cfg.trueGyroBiasRadS[2] + rng.nextGaussian() * cfg.gyroNoiseSigmaRadS
    ];

    // Small multiplicative rotation noise on Star Tracker quaternion
    const rx = rng.nextGaussian() * cfg.starTrackerSigmaRad;
    const ry = rng.nextGaussian() * cfg.starTrackerSigmaRad;
    const rz = rng.nextGaussian() * cfg.starTrackerSigmaRad;
    const ang = Math.hypot(rx, ry, rz);
    const qNoise = ang > 1e-9 ? quatFromAxisAngle([rx, ry, rz], ang) : ([1, 0, 0, 0] as Quat);
    const qMeas = quatNormalize(quatMultiply(trueQ, qNoise));

    return { omegaMeas, qMeas };
  }

  /**
   * MEKF Time Update (Predict) using bias-corrected gyroscope measurement.
   */
  public predict(omegaMeas: Vec3, dt: number): void {
    const wx = omegaMeas[0] - this.biasHat[0];
    const wy = omegaMeas[1] - this.biasHat[1];
    const wz = omegaMeas[2] - this.biasHat[2];
    this.omegaHat = [wx, wy, wz];

    // Propagate reference quaternion via exponential map
    const wNorm = Math.hypot(wx, wy, wz);
    if (wNorm > 1e-10) {
      const dq = quatFromAxisAngle([wx, wy, wz], wNorm * dt);
      this.qHat = quatNormalize(quatMultiply(this.qHat, dq));
    }

    // Discrete error-state transition Phi = [[I - [w x]dt, -I*dt], [0, I]]
    const Phi: number[][] = [
      [1, wz * dt, -wy * dt, -dt, 0, 0],
      [-wz * dt, 1, wx * dt, 0, -dt, 0],
      [wy * dt, -wx * dt, 1, 0, 0, -dt],
      [0, 0, 0, 1, 0, 0],
      [0, 0, 0, 0, 1, 0],
      [0, 0, 0, 0, 0, 1]
    ];

    const qTheta = 4e-6 * dt;
    const qBias = 1e-7 * dt;
    const Qdiag = [qTheta, qTheta, qTheta, qBias, qBias, qBias];

    const tmp = mul6(Phi, this.P);
    const Ppred = mul6(tmp, trans6(Phi));
    for (let i = 0; i < 6; i++) Ppred[i][i] += Qdiag[i];
    this.P = Ppred;
  }

  /**
   * MEKF Measurement Update using Star Tracker quaternion.
   */
  public update(qMeas: Quat, sigmaRad: number): void {
    // Multiplicative innovation: dq = qHat^-1 (x) qMeas => deltaTheta ~= 2 * sign(dq_w) * dq_v
    const dq = quatMultiply(quatConjugate(this.qHat), qMeas);
    const s = dq[0] >= 0 ? 1 : -1;
    const innov = [2 * s * dq[1], 2 * s * dq[2], 2 * s * dq[3]];
    const rVar = Math.max(1e-8, sigmaRad * sigmaRad);

    const deltaTheta: Vec3 = [0, 0, 0];

    // Sequential scalar Kalman updates for the 3 attitude error angles
    for (let m = 0; m < 3; m++) {
      const S = this.P[m][m] + rVar;
      if (S < 1e-12) continue;

      const Kcol = new Array<number>(6);
      for (let i = 0; i < 6; i++) Kcol[i] = this.P[i][m] / S;

      const y = innov[m] - deltaTheta[m];
      deltaTheta[0] += Kcol[0] * y;
      deltaTheta[1] += Kcol[1] * y;
      deltaTheta[2] += Kcol[2] * y;
      this.biasHat[0] += Kcol[3] * y;
      this.biasHat[1] += Kcol[4] * y;
      this.biasHat[2] += Kcol[5] * y;

      const rowM = [...this.P[m]];
      for (let i = 0; i < 6; i++) {
        for (let j = 0; j < 6; j++) {
          this.P[i][j] -= Kcol[i] * rowM[j];
        }
      }
    }

    // Multiplicative reset: inject deltaTheta into qHat
    const dAng = Math.hypot(deltaTheta[0], deltaTheta[1], deltaTheta[2]);
    if (dAng > 1e-10) {
      const dqCorr = quatFromAxisAngle(deltaTheta, dAng);
      this.qHat = quatNormalize(quatMultiply(this.qHat, dqCorr));
    }
  }

  public estimationErrorDeg(trueQ: Quat): number {
    return quatAngleErrorDeg(this.qHat, trueQ);
  }

  public biasErrorDegS(trueBiasRadS: Vec3): number {
    const errRad = Math.hypot(
      this.biasHat[0] - trueBiasRadS[0],
      this.biasHat[1] - trueBiasRadS[1],
      this.biasHat[2] - trueBiasRadS[2]
    );
    return (errRad * 180) / Math.PI;
  }
}

function mul6(A: number[][], B: number[][]): number[][] {
  const C = Array.from({ length: 6 }, () => new Array<number>(6).fill(0));
  for (let i = 0; i < 6; i++) {
    for (let j = 0; j < 6; j++) {
      let sum = 0;
      for (let k = 0; k < 6; k++) sum += A[i][k] * B[k][j];
      C[i][j] = sum;
    }
  }
  return C;
}

function trans6(A: number[][]): number[][] {
  return Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => A[j][i])
  );
}

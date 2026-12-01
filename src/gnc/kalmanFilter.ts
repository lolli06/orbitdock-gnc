import { N_LEO, rk4CwStep, State6, Vec3 } from './cwDynamics';

/**
 * Seeded Mulberry32 PRNG + Box-Muller Gaussian sampler for reproducible
 * LiDAR / optical relative navigation sensor noise.
 */
export class SeededGaussian {
  private state: number;

  constructor(seed: number = 421337) {
    this.state = seed >>> 0;
  }

  public nextUniform(): number {
    this.state = (this.state + 0x6d2b79f5) | 0;
    let t = Math.imul(this.state ^ (this.state >>> 15), 1 | this.state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  public nextGaussian(): number {
    const u1 = Math.max(1e-12, this.nextUniform());
    const u2 = this.nextUniform();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }
}

export interface SensorNoiseConfig {
  enabled: boolean;
  /** Base position 1-sigma noise [m] + range-proportional term */
  posSigmaBaseM: number;
  posSigmaRangeFactor: number;
  /** Velocity measurement 1-sigma noise [m/s] */
  velSigmaMs: number;
}

/**
 * Generates a noisy relative LiDAR/optical sensor measurement [x, y, z, vx, vy, vz].
 */
export function sampleLidarMeasurement(
  trueState: State6,
  config: SensorNoiseConfig,
  rng: SeededGaussian
): { measurement: State6; posSigma: number; velSigma: number } {
  if (!config.enabled) {
    return {
      measurement: [...trueState],
      posSigma: 0.01,
      velSigma: 0.002
    };
  }

  const range = Math.hypot(trueState[0], trueState[1], trueState[2]);
  const posSigma = config.posSigmaBaseM + config.posSigmaRangeFactor * range;
  const velSigma = config.velSigmaMs;

  return {
    measurement: [
      trueState[0] + rng.nextGaussian() * posSigma,
      trueState[1] + rng.nextGaussian() * posSigma,
      trueState[2] + rng.nextGaussian() * posSigma,
      trueState[3] + rng.nextGaussian() * velSigma,
      trueState[4] + rng.nextGaussian() * velSigma,
      trueState[5] + rng.nextGaussian() * velSigma
    ],
    posSigma,
    velSigma
  };
}

/**
 * 6-State Linear Kalman Filter for Relative Orbital Navigation (LVLH frame).
 * Tracks estimated state x_hat (6) and diagonal/coupled covariance P (6x6)
 * for direct position + velocity LiDAR/optical updates.
 */
export class RelativeKalmanFilter {
  public xHat: State6;
  public P: number[][];
  private n: number;

  constructor(initialEstimate: State6, n: number = N_LEO) {
    this.xHat = [...initialEstimate];
    this.n = n;
    this.P = Array.from({ length: 6 }, (_, i) =>
      Array.from({ length: 6 }, (_, j) => (i === j ? (i < 3 ? 2.5 : 0.08) : 0))
    );
  }

  /**
   * Time-update (Predict) using RK4 CW dynamics and discrete state transition Phi = I + A*dt.
   */
  public predict(u: Vec3, dt: number): void {
    this.xHat = rk4CwStep(this.xHat, u, dt, this.n);

    const n = this.n;
    const Phi: number[][] = [
      [1, 0, 0, dt, 0, 0],
      [0, 1, 0, 0, dt, 0],
      [0, 0, 1, 0, 0, dt],
      [3 * n * n * dt, 0, 0, 1, 2 * n * dt, 0],
      [0, 0, 0, -2 * n * dt, 1, 0],
      [0, 0, -n * n * dt, 0, 0, 1]
    ];

    // Process noise Q (unmodeled thruster jitter + J2/drag perturbations)
    const qPos = 1e-4 * dt;
    const qVel = 2e-5 * dt;
    const Qdiag = [qPos, qPos, qPos, qVel, qVel, qVel];

    // P_pred = Phi * P * Phi^T + Q
    const tmp = matMul6(Phi, this.P);
    const Ppred = matMul6(tmp, transpose6(Phi));
    for (let i = 0; i < 6; i++) {
      Ppred[i][i] += Qdiag[i];
    }
    this.P = Ppred;
  }

  /**
   * Measurement-update (Correct) with H = I_6 (full relative position & velocity LiDAR).
   * Uses sequential scalar updates for numerical stability and speed (exact when R is diagonal).
   */
  public update(measurement: State6, posSigma: number, velSigma: number): void {
    const rDiag = [
      posSigma * posSigma,
      posSigma * posSigma,
      posSigma * posSigma,
      velSigma * velSigma,
      velSigma * velSigma,
      velSigma * velSigma
    ];

    for (let m = 0; m < 6; m++) {
      const innov = measurement[m] - this.xHat[m];
      const S = this.P[m][m] + rDiag[m];
      if (S < 1e-12) continue;

      // Kalman gain column K = P[:, m] / S
      const Kcol = new Array<number>(6);
      for (let i = 0; i < 6; i++) {
        Kcol[i] = this.P[i][m] / S;
      }

      // State update
      for (let i = 0; i < 6; i++) {
        this.xHat[i] += Kcol[i] * innov;
      }

      // Covariance update P = (I - K e_m^T) P
      const rowM = [...this.P[m]];
      for (let i = 0; i < 6; i++) {
        for (let j = 0; j < 6; j++) {
          this.P[i][j] -= Kcol[i] * rowM[j];
        }
      }
    }
  }

  /** 3-sigma position uncertainty norm [m] */
  public position3SigmaM(): number {
    return 3 * Math.sqrt(Math.max(0, this.P[0][0] + this.P[1][1] + this.P[2][2]));
  }
}

function matMul6(A: number[][], B: number[][]): number[][] {
  const C: number[][] = Array.from({ length: 6 }, () => new Array(6).fill(0));
  for (let i = 0; i < 6; i++) {
    for (let j = 0; j < 6; j++) {
      let s = 0;
      for (let k = 0; k < 6; k++) s += A[i][k] * B[k][j];
      C[i][j] = s;
    }
  }
  return C;
}

function transpose6(A: number[][]): number[][] {
  return Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => A[j][i])
  );
}

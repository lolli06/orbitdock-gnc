import {
  DOCKING_PORT_Y_M,
  isInsideApproachCone,
  KEEP_OUT_SPHERE_RADIUS_M,
  N_LEO,
  State6,
  Vec3
} from './cwDynamics';

export type LqrProfileId = 'fuel-optimal' | 'balanced' | 'fast-capture';
export type RpodPhase = 'FLYAROUND' | 'CORRIDOR_ENTRY' | 'FINAL_APPROACH' | 'DOCKED';

export interface LqrWeights {
  label: string;
  qPos: number;
  qVel: number;
  rCtrl: number;
  maxThrustMs2: number;
}

export const LQR_PROFILES: Record<LqrProfileId, LqrWeights> = {
  'fuel-optimal': {
    label: 'Fuel-Optimal',
    qPos: 0.015,
    qVel: 0.6,
    rCtrl: 45,
    maxThrustMs2: 0.12
  },
  balanced: {
    label: 'Bilanciato (Nominale)',
    qPos: 0.045,
    qVel: 1.2,
    rCtrl: 18,
    maxThrustMs2: 0.16
  },
  'fast-capture': {
    label: 'Fast Capture',
    qPos: 0.12,
    qVel: 2.0,
    rCtrl: 8,
    maxThrustMs2: 0.24
  }
};

/** 3x6 LQR feedback gain matrix K */
export type GainMatrix3x6 = [
  [number, number, number, number, number, number],
  [number, number, number, number, number, number],
  [number, number, number, number, number, number]
];

/**
 * Builds the 6x6 Clohessy-Wiltshire state matrix A.
 */
export function buildCwMatrixA(n: number = N_LEO): number[][] {
  return [
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1, 0],
    [0, 0, 0, 0, 0, 1],
    [3 * n * n, 0, 0, 0, 2 * n, 0],
    [0, 0, 0, -2 * n, 0, 0],
    [0, 0, -n * n, 0, 0, 0]
  ];
}

/**
 * Solves the Continuous-time Algebraic Riccati Equation (CARE):
 *   A^T P + P A - P B R^-1 B^T P + Q = 0
 * by integrating the differential Riccati equation to steady state,
 * and returns the optimal LQR gain K = R^-1 B^T P (3x6).
 */
export function solveCwLqrGain(
  weights: LqrWeights,
  n: number = N_LEO
): GainMatrix3x6 {
  const A = buildCwMatrixA(n);
  const Q = [
    weights.qPos,
    weights.qPos,
    weights.qPos,
    weights.qVel,
    weights.qVel,
    weights.qVel
  ];
  const rInv = 1 / weights.rCtrl;

  // Initialize P = diag(Q)
  let P: number[][] = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => (i === j ? Q[i] : 0))
  );

  // Differential Riccati integration with small stable step
  const dt = 0.08;
  for (let iter = 0; iter < 1800; iter++) {
    const Pnext: number[][] = Array.from({ length: 6 }, () => new Array(6).fill(0));
    let maxDiff = 0;

    for (let i = 0; i < 6; i++) {
      for (let j = i; j < 6; j++) {
        // (A^T P + P A)_{ij}
        let atp = 0;
        let pa = 0;
        for (let k = 0; k < 6; k++) {
          atp += A[k][i] * P[k][j];
          pa += P[i][k] * A[k][j];
        }
        // (P B R^-1 B^T P)_{ij}, where B = [0_3x3; I_3x3]
        const pbrbp =
          rInv * (P[i][3] * P[3][j] + P[i][4] * P[4][j] + P[i][5] * P[5][j]);

        const qij = i === j ? Q[i] : 0;
        const dP = atp + pa - pbrbp + qij;
        const val = P[i][j] + dt * dP;
        Pnext[i][j] = val;
        Pnext[j][i] = val;
        maxDiff = Math.max(maxDiff, Math.abs(dP));
      }
    }
    P = Pnext;
    if (maxDiff < 1e-8) break;
  }

  // K = R^-1 B^T P -> rows 3, 4, 5 of P scaled by rInv
  return [
    [
      rInv * P[3][0],
      rInv * P[3][1],
      rInv * P[3][2],
      rInv * P[3][3],
      rInv * P[3][4],
      rInv * P[3][5]
    ],
    [
      rInv * P[4][0],
      rInv * P[4][1],
      rInv * P[4][2],
      rInv * P[4][3],
      rInv * P[4][4],
      rInv * P[4][5]
    ],
    [
      rInv * P[5][0],
      rInv * P[5][1],
      rInv * P[5][2],
      rInv * P[5][3],
      rInv * P[5][4],
      rInv * P[5][5]
    ]
  ];
}

export interface GuidanceOutput {
  phase: RpodPhase;
  controlAccel: Vec3;
  waypoint: Vec3;
  kosAvoidanceActive: boolean;
}

/**
 * Multi-phase Autonomous RPOD Guidance & LQR Control Law:
 *  - Phase 1 (FLYAROUND): If Chaser is ahead of or beside the Target outside the -V-bar
 *    corridor, navigates smoothly around the Keep-Out Sphere (radius 25m + 10m buffer)
 *    to the corridor entry waypoint [0, -48, 0].
 *  - Phase 2 (CORRIDOR_ENTRY): Aligns onto the -V-bar axis inside the +-15 deg approach cone.
 *  - Phase 3 (FINAL_APPROACH): Guided glideslope to docking port [0, -3.0, 0] with
 *    range-scheduled velocity cap so soft-docking occurs at < 0.08 m/s.
 *  - Phase 4 (DOCKED): Soft capture locked, thrusters off.
 */
export function computeRpodControl(
  estState: State6,
  K: GainMatrix3x6,
  maxThrustMs2: number,
  prevPhase: RpodPhase
): GuidanceOutput {
  const [x, y, z, vx, vy, vz] = estState;

  // Soft-capture latch is confirmed by physical docking sensor (prevPhase === 'DOCKED')
  if (prevPhase === 'DOCKED') {
    return {
      phase: 'DOCKED',
      controlAccel: [0, 0, 0],
      waypoint: [0, DOCKING_PORT_Y_M, 0],
      kosAvoidanceActive: false
    };
  }

  const radialOffset = Math.hypot(x, z);
  const inCone = isInsideApproachCone(x, y, z, -3.5);
  const targetDist = Math.hypot(x, y, z);

  // Determine active guidance phase and target waypoint
  let phase: RpodPhase = prevPhase;
  let waypoint: Vec3 = [0, DOCKING_PORT_Y_M, 0];
  let kosAvoidanceActive = false;

  if (y > -34 && !inCone) {
    // Chaser is ahead of or beside the Target: execute safe KOS fly-around
    phase = 'FLYAROUND';
    const safeR = KEEP_OUT_SPHERE_RADIUS_M + 18; // 43m safe fly-around clearance
    const signX = x >= -2 ? 1 : -1;
    if (y > 5) {
      waypoint = [signX * safeR, -12, 0];
    } else {
      waypoint = [signX * (safeR * 0.65), -56, 0];
    }
  } else if (!inCone || (y < -42 && radialOffset > 2.5)) {
    // Align onto the -V-bar approach corridor entry point before descending
    phase = 'CORRIDOR_ENTRY';
    waypoint = [0, Math.min(-46, y + 6), 0];
  } else {
    // Inside the +-15 deg docking approach cone: final glideslope to docking port
    phase = 'FINAL_APPROACH';
    waypoint = [0, DOCKING_PORT_Y_M, 0];
  }

  // Position error relative to current waypoint
  const ex = x - waypoint[0];
  const ey = y - waypoint[1];
  const ez = z - waypoint[2];
  const wpDist = Math.hypot(ex, ey, ez);

  // Keep-out sphere repulsive safety barrier when outside docking corridor
  let repX = 0;
  let repY = 0;
  let repZ = 0;
  const kosGuardR = KEEP_OUT_SPHERE_RADIUS_M + 9.0;
  if (!inCone && targetDist < kosGuardR && targetDist > 0.1) {
    kosAvoidanceActive = true;
    const penetration = (kosGuardR - targetDist) / 9.0;
    const pushMag = maxThrustMs2 * Math.min(1.0, 0.45 + penetration * 0.8);
    repX = (x / targetDist) * pushMag;
    repY = (y / targetDist) * pushMag;
    repZ = (z / targetDist) * pushMag;
  }

  // Anti-windup glideslope velocity reference (braking-distance limited!)
  // Ensures Chaser never overshoots due to RCS thruster saturation.
  let vRefX = 0;
  let vRefY = 0;
  let vRefZ = 0;
  let posScale = 1.0;

  if (wpDist > 0.5) {
    const maxCruise = phase === 'FINAL_APPROACH' ? 1.0 : 1.6;
    // Braking limit with generous margin for -18% thruster efficiency dispersion
    const vBrake = Math.sqrt(2 * 0.25 * maxThrustMs2 * wpDist);
    const vGlide = phase === 'FINAL_APPROACH' ? 0.045 * wpDist : 0.08 * wpDist;
    const vTarget = Math.min(maxCruise, vBrake, vGlide);

    vRefX = (-ex / wpDist) * vTarget;
    vRefY = (-ey / wpDist) * vTarget;
    vRefZ = (-ez / wpDist) * vTarget;

    // Limit effective position error fed to linear LQR to avoid actuator saturation windup
    const maxLinearErr = 6.0;
    if (wpDist > maxLinearErr) {
      posScale = maxLinearErr / wpDist;
    }
  }

  const err: State6 = [
    ex * posScale,
    ey * posScale,
    ez * posScale,
    vx - vRefX,
    vy - vRefY,
    vz - vRefZ
  ];

  let ux = -(
    K[0][0] * err[0] +
    K[0][1] * err[1] +
    K[0][2] * err[2] +
    K[0][3] * err[3] +
    K[0][4] * err[4] +
    K[0][5] * err[5]
  ) + repX;

  let uy = -(
    K[1][0] * err[0] +
    K[1][1] * err[1] +
    K[1][2] * err[2] +
    K[1][3] * err[3] +
    K[1][4] * err[4] +
    K[1][5] * err[5]
  ) + repY;

  let uz = -(
    K[2][0] * err[0] +
    K[2][1] * err[1] +
    K[2][2] * err[2] +
    K[2][3] * err[3] +
    K[2][4] * err[4] +
    K[2][5] * err[5]
  ) + repZ;

  // Enforce lateral centering & overdamped terminal braking inside Final Approach cone
  if (phase === 'FINAL_APPROACH') {
    ux -= 0.04 * x + 0.2 * vx;
    uz -= 0.04 * z + 0.2 * vz;
    if (y > DOCKING_PORT_Y_M - 8.0 && vy > 0.08) {
      uy -= 0.22 * vy;
    }
  }

  // Actuator saturation (per-axis RCS thrusters)
  const clamp = (val: number) =>
    Math.max(-maxThrustMs2, Math.min(maxThrustMs2, val));

  return {
    phase,
    controlAccel: [clamp(ux), clamp(uy), clamp(uz)],
    waypoint,
    kosAvoidanceActive
  };
}

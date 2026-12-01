/**
 * Clohessy-Wiltshire (Hill) Relative Orbital Dynamics in the LVLH Frame
 *
 * Coordinate convention (Target-centered LVLH):
 *  - x: Radial (R-bar, outward from Earth center) [m]
 *  - y: Along-track (V-bar, Target orbital velocity direction) [m]
 *  - z: Cross-track (H-bar, orbital angular momentum direction) [m]
 *  - State6 = [x, y, z, vx, vy, vz] in [m, m/s]
 */

export const MU_EARTH_M3_S2 = 3.986004418e14;
export const EARTH_RADIUS_M = 6_378_137;
export const DEFAULT_ALTITUDE_M = 420_000; // 420 km ISS / LEO Servicing orbit
export const J2_EARTH = 1.08262668e-3;
export const RHO_LEO_420KM = 3.8e-12; // Atmospheric density at 420 km [kg/m^3]

export type State6 = [number, number, number, number, number, number];
export type Vec3 = [number, number, number];

export interface PlantPerturbations {
  enabled: boolean;
  /** Target orbital inclination [rad] (51.6 deg ISS orbit) */
  inclinationRad: number;
  /** Differential ballistic coefficient Delta(Cd*A/m) [m^2/kg] */
  deltaBallisticCoeff: number;
}

export const DEFAULT_PERTURBATIONS: PlantPerturbations = {
  enabled: true,
  inclinationRad: (51.6 * Math.PI) / 180,
  deltaBallisticCoeff: 0.008 // Chaser vs Target drag area/mass mismatch
};

/** Orbital mean motion n = sqrt(mu / a^3) in rad/s */
export function meanMotion(altitudeM: number = DEFAULT_ALTITUDE_M): number {
  const a = EARTH_RADIUS_M + altitudeM;
  return Math.sqrt(MU_EARTH_M3_S2 / (a * a * a));
}

export const N_LEO = meanMotion(DEFAULT_ALTITUDE_M); // ~0.001127 rad/s

/**
 * Computes realistic nonlinear orbital perturbation accelerations in LVLH [m/s^2]:
 *  1. Nonlinear 2-body gravity residual beyond linear CW approximation
 *  2. Differential J2 Earth oblateness gravity gradient (Schweighart-Sedwick)
 *  3. Differential atmospheric drag along -V-bar at 420 km LEO
 */
export function computeNonlinearPerturbations(
  state: State6,
  tSec: number,
  n: number = N_LEO,
  cfg: PlantPerturbations = DEFAULT_PERTURBATIONS
): Vec3 {
  if (!cfg.enabled) return [0, 0, 0];

  const [x, y, z] = state;
  const r0 = EARTH_RADIUS_M + DEFAULT_ALTITUDE_M;

  // 1. Exact nonlinear inverse-square gravity residual vs CW linear term
  const rx = r0 + x;
  const rMag = Math.sqrt(rx * rx + y * y + z * z);
  const muOverR3 = MU_EARTH_M3_S2 / (rMag * rMag * rMag);
  const muOverR03 = n * n;
  const nlX = -muOverR3 * rx + muOverR03 * r0 - 2 * muOverR03 * x;
  const nlY = -muOverR3 * y + muOverR03 * y;
  const nlZ = -muOverR3 * z + muOverR03 * z;

  // 2. Differential J2 oblateness acceleration in LVLH
  const uLat = n * tSec;
  const sinI = Math.sin(cfg.inclinationRad);
  const sin2I = sinI * sinI;
  const sJ2 =
    ((3 * J2_EARTH * EARTH_RADIUS_M * EARTH_RADIUS_M) / (8 * r0 * r0)) *
    (1 + 3 * Math.cos(2 * cfg.inclinationRad));
  const j2Factor = n * n * (4 * sJ2);
  const j2X = j2Factor * x + 1.5e-6 * sin2I * Math.cos(2 * uLat);
  const j2Y = -0.5 * j2Factor * y;
  const j2Z = -j2Factor * z - 1.2e-6 * Math.sin(2 * cfg.inclinationRad) * Math.sin(uLat);

  // 3. Differential atmospheric drag along -V-bar (-y)
  const vOrb = n * r0;
  const dragY = -0.5 * RHO_LEO_420KM * vOrb * vOrb * cfg.deltaBallisticCoeff;

  return [nlX + j2X, nlY + j2Y + dragY, nlZ + j2Z];
}

/**
 * Evaluates d(state)/dt for the Clohessy-Wiltshire equations with control acceleration u [m/s^2],
 * optionally adding nonlinear J2 + atmospheric drag + 2-body gravity residual.
 */
export function cwDerivatives(
  state: State6,
  u: Vec3,
  n: number = N_LEO,
  tSec: number = 0,
  perturbations?: PlantPerturbations
): State6 {
  const [x, , z, vx, vy, vz] = state;
  let ax = 3 * n * n * x + 2 * n * vy + u[0];
  let ay = -2 * n * vx + u[1];
  let az = -n * n * z + u[2];

  if (perturbations?.enabled) {
    const [px, py, pz] = computeNonlinearPerturbations(state, tSec, n, perturbations);
    ax += px;
    ay += py;
    az += pz;
  }

  return [vx, vy, vz, ax, ay, az];
}

/**
 * 4th-order Runge-Kutta (RK4) integration step for Clohessy-Wiltshire dynamics
 * under zero-order-hold control acceleration u [m/s^2].
 */
export function rk4CwStep(
  state: State6,
  u: Vec3,
  dt: number,
  n: number = N_LEO,
  tSec: number = 0,
  perturbations?: PlantPerturbations
): State6 {
  const k1 = cwDerivatives(state, u, n, tSec, perturbations);

  const s2: State6 = [
    state[0] + 0.5 * dt * k1[0],
    state[1] + 0.5 * dt * k1[1],
    state[2] + 0.5 * dt * k1[2],
    state[3] + 0.5 * dt * k1[3],
    state[4] + 0.5 * dt * k1[4],
    state[5] + 0.5 * dt * k1[5]
  ];
  const k2 = cwDerivatives(s2, u, n, tSec + 0.5 * dt, perturbations);

  const s3: State6 = [
    state[0] + 0.5 * dt * k2[0],
    state[1] + 0.5 * dt * k2[1],
    state[2] + 0.5 * dt * k2[2],
    state[3] + 0.5 * dt * k2[3],
    state[4] + 0.5 * dt * k2[4],
    state[5] + 0.5 * dt * k2[5]
  ];
  const k3 = cwDerivatives(s3, u, n, tSec + 0.5 * dt, perturbations);

  const s4: State6 = [
    state[0] + dt * k3[0],
    state[1] + dt * k3[1],
    state[2] + dt * k3[2],
    state[3] + dt * k3[3],
    state[4] + dt * k3[4],
    state[5] + dt * k3[5]
  ];
  const k4 = cwDerivatives(s4, u, n, tSec + dt, perturbations);

  return [
    state[0] + (dt / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
    state[1] + (dt / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
    state[2] + (dt / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
    state[3] + (dt / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
    state[4] + (dt / 6) * (k1[4] + 2 * k2[4] + 2 * k3[4] + k4[4]),
    state[5] + (dt / 6) * (k1[5] + 2 * k2[5] + 2 * k3[5] + k4[5])
  ];
}

/**
 * Exact analytical Clohessy-Wiltshire propagation for ballistic (u = 0) motion.
 * Used as ground-truth reference in unit tests to validate the RK4 integrator.
 */
export function cwAnalyticalPropagate(
  state0: State6,
  t: number,
  n: number = N_LEO
): State6 {
  const [x0, y0, z0, vx0, vy0, vz0] = state0;
  const nt = n * t;
  const c = Math.cos(nt);
  const s = Math.sin(nt);

  const x = (4 - 3 * c) * x0 + (s / n) * vx0 + ((2 / n) * (1 - c)) * vy0;
  const y =
    6 * (s - nt) * x0 +
    y0 -
    ((2 / n) * (1 - c)) * vx0 +
    ((4 * s - 3 * nt) / n) * vy0;
  const z = c * z0 + (s / n) * vz0;

  const vx = 3 * n * s * x0 + c * vx0 + 2 * s * vy0;
  const vy = 6 * n * (c - 1) * x0 - 2 * s * vx0 + (4 * c - 3) * vy0;
  const vz = -n * s * z0 + c * vz0;

  return [x, y, z, vx, vy, vz];
}

/**
 * Safety geometry constants for LEO RPOD docking.
 */
export const KEEP_OUT_SPHERE_RADIUS_M = 25;
export const DOCKING_PORT_Y_M = -3.0; // Docking collar located at -3.0 m on -V-bar
export const APPROACH_CONE_HALF_ANGLE_DEG = 15;
export const APPROACH_CONE_TAN = Math.tan((APPROACH_CONE_HALF_ANGLE_DEG * Math.PI) / 180);

/**
 * Checks whether position [x, y, z] lies inside the -V-bar docking approach cone
 * originating at the docking port (0, DOCKING_PORT_Y_M, 0).
 */
export function isInsideApproachCone(
  x: number,
  y: number,
  z: number,
  marginDeg: number = 0
): boolean {
  const axial = DOCKING_PORT_Y_M - y; // positive when approaching from -V-bar (y < -3)
  if (axial < -0.5) return false;
  const radial = Math.hypot(x, z);
  const tanAngle = Math.tan(((APPROACH_CONE_HALF_ANGLE_DEG + marginDeg) * Math.PI) / 180);
  // Allow a small 0.6 m docking collar tolerance at the port apex
  return radial <= Math.max(0.6, axial * tanAngle + 0.5);
}

/**
 * Checks whether position [x, y, z] violates the Keep-Out Sphere (KOS).
 * Entering the KOS is permitted ONLY when inside the -V-bar docking approach cone.
 */
export function isKosViolated(x: number, y: number, z: number): boolean {
  const dist = Math.hypot(x, y, z);
  if (dist >= KEEP_OUT_SPHERE_RADIUS_M) return false;
  return !isInsideApproachCone(x, y, z, 2.0);
}

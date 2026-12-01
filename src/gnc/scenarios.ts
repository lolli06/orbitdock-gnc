import {
  AttitudeState,
  CHASER_INERTIA,
  computeAttitudeControl,
  quatAngleErrorDeg,
  quatFromAxisAngle,
  rk4AttitudeStep
} from './attitude6dof';
import {
  DEFAULT_PERTURBATIONS,
  DOCKING_PORT_Y_M,
  isInsideApproachCone,
  isKosViolated,
  KEEP_OUT_SPHERE_RADIUS_M,
  N_LEO,
  PlantPerturbations,
  rk4CwStep,
  State6,
  Vec3
} from './cwDynamics';
import {
  RelativeKalmanFilter,
  sampleLidarMeasurement,
  SeededGaussian,
  SensorNoiseConfig
} from './kalmanFilter';
import {
  computeRpodControl,
  GainMatrix3x6,
  LQR_PROFILES,
  LqrProfileId,
  RpodPhase,
  solveCwLqrGain
} from './lqrController';
import { computeMpcControl } from './mpcController';
import {
  AttitudeMEKF,
  AttitudeSensorConfig,
  DEFAULT_ATTITUDE_SENSORS
} from './mekf';
import { RedundantRcsBank } from './thrusterBank';

export type RpodScenarioId =
  | 'vbar-docking'
  | 'rbar-flyaround'
  | 'noisy-servicing'
  | 'tumbling-capture';

export type ControllerMode = 'lqr' | 'mpc';

export interface RpodScenario {
  id: RpodScenarioId;
  name: string;
  subtitle: string;
  description: string;
  initialState: State6;
  chaserMassKg: number;
  rcsIspSec: number;
  defaultNoise: SensorNoiseConfig;
  /** Target initial angular rate around V-bar docking axis [deg/s] */
  targetSpinDegS: number;
  /** Chaser initial attitude misalignment [deg] */
  chaserInitTiltDeg: number;
}

export const RPOD_SCENARIOS: Record<RpodScenarioId, RpodScenario> = {
  'vbar-docking': {
    id: 'vbar-docking',
    name: 'V-Bar Final Approach (Refueling)',
    subtitle: 'Avvicinamento nominale lungo -V-bar da 140 m',
    description:
      'Profilo standard ISS / In-Orbit Refueling: inserimento nel cono ±15° lungo -V-bar con controllo ottimo LQR/MPC, perturbazioni J2+Drag e soft-docking a < 0.08 m/s.',
    initialState: [-14, -140, 16, 0.05, 0.25, -0.04],
    chaserMassKg: 1200,
    rcsIspSec: 230,
    defaultNoise: {
      enabled: true,
      posSigmaBaseM: 0.08,
      posSigmaRangeFactor: 0.008,
      velSigmaMs: 0.015
    },
    targetSpinDegS: 0,
    chaserInitTiltDeg: 18
  },
  'rbar-flyaround': {
    id: 'rbar-flyaround',
    name: 'R-Bar Fly-Around + KOS Avoidance',
    subtitle: 'Aggiramento Keep-Out Sphere (25 m) da +V-bar',
    description:
      'Il Chaser parte davanti al Target (+V-bar): la guida autonoma esegue un fly-around sicuro attorno alla Keep-Out Sphere (25 m) prima di entrare nel corridoio di attracco.',
    initialState: [32, 75, -18, -0.04, -0.15, 0.05],
    chaserMassKg: 1200,
    rcsIspSec: 230,
    defaultNoise: {
      enabled: true,
      posSigmaBaseM: 0.08,
      posSigmaRangeFactor: 0.008,
      velSigmaMs: 0.015
    },
    targetSpinDegS: 0,
    chaserInitTiltDeg: 25
  },
  'noisy-servicing': {
    id: 'noisy-servicing',
    name: 'High-Noise LiDAR Servicing',
    subtitle: 'Avvicinamento fuori piano con rumore sensori elevato',
    description:
      'Stress test del Filtro di Kalman + GNC: partenza fuori piano (H-bar 42 m) con rumore LiDAR amplificato e perturbazioni non lineari J2+Drag.',
    initialState: [-34, -115, 42, 0.1, 0.15, -0.12],
    chaserMassKg: 850,
    rcsIspSec: 220,
    defaultNoise: {
      enabled: true,
      posSigmaBaseM: 0.2,
      posSigmaRangeFactor: 0.018,
      velSigmaMs: 0.035
    },
    targetSpinDegS: 0,
    chaserInitTiltDeg: 22
  },
  'tumbling-capture': {
    id: 'tumbling-capture',
    name: 'Tumbling Target 6-DOF Capture',
    subtitle: 'Target in rotazione (4.5°/s) · Sincronizzazione Quaternioni',
    description:
      'Cattura 6-DOF di un satellite non cooperativo in rotazione attorno a V-bar: il Chaser sincronizza assetto e velocità angolare tramite controllore a quaternioni + ruote di reazione.',
    initialState: [-18, -110, 22, 0.06, 0.2, -0.05],
    chaserMassKg: 1100,
    rcsIspSec: 230,
    defaultNoise: {
      enabled: true,
      posSigmaBaseM: 0.1,
      posSigmaRangeFactor: 0.009,
      velSigmaMs: 0.018
    },
    targetSpinDegS: 4.5,
    chaserInitTiltDeg: 38
  }
};

export interface TelemetryPoint {
  t: number;
  rangeM: number;
  portDistM: number;
  closingSpeedMs: number;
  thrustNormMs2: number;
  kalmanPosErrM: number;
  rawPosErrM: number;
  attitudeErrDeg: number;
  mekfErrDeg: number;
  deltaVMs: number;
}

export class RpodSimulation {
  public scenario: RpodScenario;
  public lqrProfileId: LqrProfileId;
  public controllerMode: ControllerMode;
  public noiseConfig: SensorNoiseConfig;
  public perturbations: PlantPerturbations;

  public timeSec: number = 0;
  public trueState: State6;
  public measuredState: State6;
  public kalman: RelativeKalmanFilter;
  public phase: RpodPhase = 'CORRIDOR_ENTRY';
  public lastControl: Vec3 = [0, 0, 0];
  public activeWaypoint: Vec3 = [0, DOCKING_PORT_Y_M, 0];
  public kosAvoidanceActive: boolean = false;
  public predictedHorizon: Vec3[] = [];

  // 6-DOF Attitude states (quaternions + body angular rates + MEKF estimator)
  public targetAttitude: AttitudeState;
  public chaserAttitude: AttitudeState;
  public mekf: AttitudeMEKF;
  public attitudeSensors: AttitudeSensorConfig;
  public lastTorqueNm: Vec3 = [0, 0, 0];
  public attitudeErrorDeg: number = 0;
  public mekfErrorDeg: number = 0;

  // 12-Thruster Redundant PWM RCS Bank
  public rcsBank: RedundantRcsBank;

  public cumulativeDeltaVMs: number = 0;
  public kosViolationsCount: number = 0;
  public minKosClearanceM: number = Infinity;

  public lidarBlackoutRemainingSec: number = 0;
  public thrusterEfficiency: number = 1.0;

  public trueTrail: Vec3[] = [];
  public estTrail: Vec3[] = [];
  public measTrail: Vec3[] = [];
  public telemetry: TelemetryPoint[] = [];

  private K: GainMatrix3x6;
  private weights = LQR_PROFILES.balanced;
  private maxThrustMs2: number;
  private rng: SeededGaussian;
  private lastTelemetryTime: number = -999;

  constructor(
    scenarioId: RpodScenarioId = 'vbar-docking',
    lqrProfileId: LqrProfileId = 'balanced',
    noiseEnabled: boolean = true,
    seed: number = 421337,
    options?: {
      initialStateOverride?: State6;
      thrusterEfficiency?: number;
      chaserMassKgOverride?: number;
      controllerMode?: ControllerMode;
      perturbationsEnabled?: boolean;
    }
  ) {
    const base = RPOD_SCENARIOS[scenarioId];
    this.scenario = {
      ...base,
      chaserMassKg: options?.chaserMassKgOverride ?? base.chaserMassKg
    };
    this.lqrProfileId = lqrProfileId;
    this.controllerMode = options?.controllerMode ?? 'lqr';
    this.noiseConfig = {
      ...this.scenario.defaultNoise,
      enabled: noiseEnabled
    };
    this.perturbations = {
      ...DEFAULT_PERTURBATIONS,
      enabled: options?.perturbationsEnabled ?? true
    };
    this.rng = new SeededGaussian(seed);
    this.thrusterEfficiency = options?.thrusterEfficiency ?? 1.0;

    this.weights = LQR_PROFILES[lqrProfileId];
    this.K = solveCwLqrGain(this.weights, N_LEO);
    this.maxThrustMs2 = this.weights.maxThrustMs2;
    this.rcsBank = new RedundantRcsBank(this.maxThrustMs2);

    this.trueState = options?.initialStateOverride
      ? [...options.initialStateOverride]
      : [...this.scenario.initialState];
    this.measuredState = [...this.trueState];
    this.kalman = new RelativeKalmanFilter(this.trueState, N_LEO);

    // Initialize 6-DOF attitude states & MEKF estimator
    const spinRadS = (this.scenario.targetSpinDegS * Math.PI) / 180;
    this.targetAttitude = {
      q: [1, 0, 0, 0],
      omega: [spinRadS, 0, 0] // spin around docking axis (Three +X / LVLH V-bar)
    };
    const initTiltRad = (this.scenario.chaserInitTiltDeg * Math.PI) / 180;
    this.chaserAttitude = {
      q: quatFromAxisAngle([0.6, 0.5, 0.62], initTiltRad),
      omega: [0, 0, 0]
    };
    this.attitudeSensors = {
      ...DEFAULT_ATTITUDE_SENSORS,
      enabled: noiseEnabled
    };
    this.mekf = new AttitudeMEKF(this.chaserAttitude.q);
    this.attitudeErrorDeg = quatAngleErrorDeg(
      this.chaserAttitude.q,
      this.targetAttitude.q
    );
    this.mekfErrorDeg = this.mekf.estimationErrorDeg(this.chaserAttitude.q);

    this.recordSample();
  }

  /** Injects or clears a single RCS nozzle failure (e.g. '-Y1' braking thruster) */
  public setThrusterFault(thrusterId: string, failed: boolean): void {
    this.rcsBank.setThrusterHealth(thrusterId, !failed);
  }

  /** Injects a temporary LiDAR/optical sensor blackout (dead-reckoning test) */
  public triggerLidarBlackout(durationSec: number = 8.0): void {
    this.lidarBlackoutRemainingSec = Math.max(
      this.lidarBlackoutRemainingSec,
      durationSec
    );
  }

  public isLidarBlackout(): boolean {
    return this.lidarBlackoutRemainingSec > 0;
  }

  public step(dt: number = 0.25): void {
    // Target always continues its rigid-body spin (even after docking, locked together)
    this.targetAttitude = rk4AttitudeStep(
      this.targetAttitude,
      [0, 0, 0],
      dt,
      CHASER_INERTIA
    );

    if (this.phase === 'DOCKED') {
      this.lastControl = [0, 0, 0];
      this.predictedHorizon = [];
      this.chaserAttitude = {
        q: [...this.targetAttitude.q],
        omega: [...this.targetAttitude.omega]
      };
      this.attitudeErrorDeg = 0;
      return;
    }

    // 1. Guidance & Optimal Control (CARE-LQR or Receding-Horizon Constrained MPC)
    if (this.controllerMode === 'mpc') {
      const mpcOut = computeMpcControl(
        this.kalman.xHat,
        this.weights,
        this.phase,
        N_LEO
      );
      this.phase = mpcOut.phase;
      this.lastControl = mpcOut.controlAccel;
      this.activeWaypoint = mpcOut.waypoint;
      this.kosAvoidanceActive = mpcOut.kosAvoidanceActive;
      this.predictedHorizon = mpcOut.predictedHorizon;
    } else {
      const lqrOut = computeRpodControl(
        this.kalman.xHat,
        this.K,
        this.maxThrustMs2,
        this.phase
      );
      this.phase = lqrOut.phase;
      this.lastControl = lqrOut.controlAccel;
      this.activeWaypoint = lqrOut.waypoint;
      this.kosAvoidanceActive = lqrOut.kosAvoidanceActive;
      this.predictedHorizon = [];
    }

    // 2. 6-DOF Attitude Sensor Fusion (MEKF) + Closed-Loop Quaternion PD Control
    const { omegaMeas, qMeas } = AttitudeMEKF.sampleSensors(
      this.chaserAttitude.q,
      this.chaserAttitude.omega,
      this.attitudeSensors,
      this.rng
    );
    this.mekf.predict(omegaMeas, dt);
    this.mekf.update(qMeas, this.attitudeSensors.starTrackerSigmaRad);
    this.mekfErrorDeg = this.mekf.estimationErrorDeg(this.chaserAttitude.q);

    // Control computed on MEKF estimated attitude (true closed-loop sensor fusion!)
    this.lastTorqueNm = computeAttitudeControl(
      { q: this.mekf.qHat, omega: this.mekf.omegaHat },
      this.targetAttitude,
      CHASER_INERTIA
    );
    this.chaserAttitude = rk4AttitudeStep(
      this.chaserAttitude,
      this.lastTorqueNm,
      dt,
      CHASER_INERTIA
    );
    this.attitudeErrorDeg = quatAngleErrorDeg(
      this.chaserAttitude.q,
      this.targetAttitude.q
    );

    // 3. Allocate commanded acceleration through 12-thruster PWM RCS bank & propagate true nonlinear plant
    const appliedAccel = this.rcsBank.allocate(
      this.lastControl,
      this.thrusterEfficiency
    );
    this.trueState = rk4CwStep(
      this.trueState,
      appliedAccel,
      dt,
      N_LEO,
      this.timeSec,
      this.perturbations
    );
    this.timeSec += dt;

    // 4. Accumulate Delta-V (L1 norm across 3 orthogonal RCS thruster axes)
    const uMag =
      Math.abs(appliedAccel[0]) +
      Math.abs(appliedAccel[1]) +
      Math.abs(appliedAccel[2]);
    this.cumulativeDeltaVMs += uMag * dt;

    // 5. Safety check: Keep-Out Sphere & Approach Cone
    const [tx, ty, tz] = this.trueState;
    const distOrigin = Math.hypot(tx, ty, tz);
    if (!isInsideApproachCone(tx, ty, tz, 2)) {
      this.minKosClearanceM = Math.min(
        this.minKosClearanceM,
        distOrigin - KEEP_OUT_SPHERE_RADIUS_M
      );
    }
    if (isKosViolated(tx, ty, tz)) {
      this.kosViolationsCount += 1;
    }

    // 6. LiDAR measurement + Kalman Filter predict & (if no blackout) update
    this.kalman.predict(this.lastControl, dt);
    if (this.lidarBlackoutRemainingSec > 0) {
      this.lidarBlackoutRemainingSec = Math.max(
        0,
        this.lidarBlackoutRemainingSec - dt
      );
      this.measuredState = [...this.kalman.xHat];
    } else {
      const { measurement, posSigma, velSigma } = sampleLidarMeasurement(
        this.trueState,
        this.noiseConfig,
        this.rng
      );
      this.measuredState = measurement;
      this.kalman.update(measurement, posSigma, velSigma);
    }

    // 7. Physical 6-DOF soft-docking latch check (position + velocity + attitude alignment)
    const portDist = Math.hypot(tx, ty - DOCKING_PORT_Y_M, tz);
    const speed = Math.hypot(
      this.trueState[3],
      this.trueState[4],
      this.trueState[5]
    );
    if (
      portDist < 0.25 &&
      speed < 0.1 &&
      this.attitudeErrorDeg < 4.0 &&
      isInsideApproachCone(tx, ty, tz, 2)
    ) {
      this.phase = 'DOCKED';
      this.lastControl = [0, 0, 0];
      this.predictedHorizon = [];
    }

    // Record trails & telemetry at 1 Hz
    if (this.timeSec - this.lastTelemetryTime >= 1.0 || this.phase === 'DOCKED') {
      this.recordSample();
    }
  }

  private recordSample(): void {
    this.lastTelemetryTime = this.timeSec;
    const [tx, ty, tz, tvx, tvy, tvz] = this.trueState;
    const [ex, ey, ez] = this.kalman.xHat;
    const [mx, my, mz] = this.measuredState;

    this.trueTrail.push([tx, ty, tz]);
    this.estTrail.push([ex, ey, ez]);
    this.measTrail.push([mx, my, mz]);

    const portDistM = Math.hypot(tx, ty - DOCKING_PORT_Y_M, tz);
    const rangeM = Math.hypot(tx, ty, tz);
    const closingSpeedMs = Math.hypot(tvx, tvy, tvz);
    const thrustNormMs2 = Math.hypot(
      this.lastControl[0],
      this.lastControl[1],
      this.lastControl[2]
    );
    const kalmanPosErrM = Math.hypot(tx - ex, ty - ey, tz - ez);
    const rawPosErrM = Math.hypot(tx - mx, ty - my, tz - mz);

    this.telemetry.push({
      t: this.timeSec,
      rangeM,
      portDistM,
      closingSpeedMs,
      thrustNormMs2,
      kalmanPosErrM,
      rawPosErrM,
      attitudeErrDeg: this.attitudeErrorDeg,
      mekfErrDeg: this.mekfErrorDeg,
      deltaVMs: this.cumulativeDeltaVMs
    });
  }

  /** RCS propellant consumed via Tsiolkovsky rocket equation [kg] */
  public rcsFuelUsedKg(): number {
    const g0 = 9.80665;
    const massRatio = Math.exp(
      this.cumulativeDeltaVMs / (this.scenario.rcsIspSec * g0)
    );
    return this.scenario.chaserMassKg * (massRatio - 1);
  }
}

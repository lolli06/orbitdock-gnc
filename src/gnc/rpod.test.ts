import { describe, expect, it } from 'vitest';
import {
  computeNonlinearPerturbations,
  cwAnalyticalPropagate,
  DEFAULT_PERTURBATIONS,
  DOCKING_PORT_Y_M,
  N_LEO,
  rk4CwStep,
  State6
} from './cwDynamics';
import { LQR_PROFILES, solveCwLqrGain } from './lqrController';
import { runMonteCarloCampaign } from './monteCarlo';
import { RpodScenarioId, RpodSimulation } from './scenarios';

describe('OrbitDock GNC — Clohessy-Wiltshire, LQR & Kalman Filter Verification', () => {
  it('matches exact analytical Clohessy-Wiltshire solution within 1e-6 m over half an orbit', () => {
    const s0: State6 = [25, -120, 18, 0.08, -0.05, 0.04];
    const dt = 0.5;
    const steps = 4000; // 2000 seconds (~33 min)

    let sNum: State6 = [...s0];
    for (let i = 0; i < steps; i++) {
      sNum = rk4CwStep(sNum, [0, 0, 0], dt, N_LEO);
    }

    const sExact = cwAnalyticalPropagate(s0, dt * steps, N_LEO);
    const posErr = Math.hypot(
      sNum[0] - sExact[0],
      sNum[1] - sExact[1],
      sNum[2] - sExact[2]
    );
    const velErr = Math.hypot(
      sNum[3] - sExact[3],
      sNum[4] - sExact[4],
      sNum[5] - sExact[5]
    );

    expect(posErr).toBeLessThan(1e-6);
    expect(velErr).toBeLessThan(1e-8);
  });

  it('computes a valid stabilizing CARE LQR gain matrix K for all tuning profiles', () => {
    for (const profile of Object.values(LQR_PROFILES)) {
      const K = solveCwLqrGain(profile, N_LEO);
      // Diagonal position and velocity gains must be strictly positive
      expect(K[0][0]).toBeGreaterThan(0);
      expect(K[1][1]).toBeGreaterThan(0);
      expect(K[2][2]).toBeGreaterThan(0);
      expect(K[0][3]).toBeGreaterThan(0);
      expect(K[1][4]).toBeGreaterThan(0);
      expect(K[2][5]).toBeGreaterThan(0);
    }
  });

  it.each<RpodScenarioId>(['vbar-docking', 'rbar-flyaround', 'noisy-servicing'])(
    'autonomously docks safely with ZERO Keep-Out Sphere violations in scenario: %s',
    (scenarioId) => {
      const sim = new RpodSimulation(scenarioId, 'balanced', true, 421337);

      // Run up to 1200 seconds of simulated flight (dt = 0.25 s)
      for (let i = 0; i < 4800 && sim.phase !== 'DOCKED'; i++) {
        sim.step(0.25);
      }

      const [x, y, z, vx, vy, vz] = sim.trueState;
      const finalPortErr = Math.hypot(x, y - DOCKING_PORT_Y_M, z);
      const finalSpeed = Math.hypot(vx, vy, vz);

      expect(sim.phase).toBe('DOCKED');
      expect(sim.kosViolationsCount).toBe(0);
      expect(finalPortErr).toBeLessThan(0.26);
      expect(finalSpeed).toBeLessThan(0.11);
      expect(sim.cumulativeDeltaVMs).toBeGreaterThan(0.2);
      expect(sim.cumulativeDeltaVMs).toBeLessThan(25);
    }
  );

  it('Kalman filter reduces position RMSE compared to raw noisy LiDAR measurements', () => {
    const sim = new RpodSimulation('noisy-servicing', 'balanced', true, 12345);
    for (let i = 0; i < 1600 && sim.phase !== 'DOCKED'; i++) {
      sim.step(0.25);
    }

    // Ignore first 5 seconds of filter burn-in
    const samples = sim.telemetry.slice(5);
    const meanKalmanErr =
      samples.reduce((acc, s) => acc + s.kalmanPosErrM, 0) / samples.length;
    const meanRawErr =
      samples.reduce((acc, s) => acc + s.rawPosErrM, 0) / samples.length;

    expect(meanKalmanErr).toBeLessThan(meanRawErr * 0.7);
  });

  it('survives an 8-second mid-course LiDAR blackout via Kalman dead-reckoning and docks safely', () => {
    const sim = new RpodSimulation('vbar-docking', 'balanced', true, 777);

    // Fly 20 seconds nominally
    for (let i = 0; i < 80; i++) sim.step(0.25);
    const sigmaBefore = sim.kalman.position3SigmaM();

    // Inject 8s LiDAR blackout
    sim.triggerLidarBlackout(8.0);
    for (let i = 0; i < 32; i++) sim.step(0.25);
    const sigmaEndBlackout = sim.kalman.position3SigmaM();

    // Covariance must grow during dead reckoning
    expect(sigmaEndBlackout).toBeGreaterThan(sigmaBefore);

    // Recover LiDAR and continue to docking
    for (let i = 0; i < 40; i++) sim.step(0.25);
    const sigmaAfterRecovery = sim.kalman.position3SigmaM();
    expect(sigmaAfterRecovery).toBeLessThan(sigmaEndBlackout);

    for (let i = 0; i < 4000 && sim.phase !== 'DOCKED'; i++) sim.step(0.25);
    expect(sim.phase).toBe('DOCKED');
    expect(sim.kosViolationsCount).toBe(0);
  });

  it('achieves 100% docking success and 0 KOS violations across a 30-run Monte Carlo campaign', () => {
    const report = runMonteCarloCampaign('vbar-docking', 'balanced', 30, 9001);
    expect(report.successCount).toBe(30);
    expect(report.successRatePct).toBe(100);
    expect(report.totalKosViolations).toBe(0);
    expect(report.maxPortErrM).toBeLessThan(0.26);
  });

  it('synchronizes 6-DOF quaternion attitude with a tumbling Target (4.5 deg/s) and docks safely', () => {
    const sim = new RpodSimulation('tumbling-capture', 'balanced', true, 421337, {
      controllerMode: 'lqr',
      perturbationsEnabled: true
    });

    expect(sim.attitudeErrorDeg).toBeGreaterThan(30);

    for (let i = 0; i < 4800 && sim.phase !== 'DOCKED'; i++) {
      sim.step(0.25);
    }

    const q = sim.chaserAttitude.q;
    const qNorm = Math.hypot(q[0], q[1], q[2], q[3]);
    expect(qNorm).toBeCloseTo(1.0, 6);
    expect(sim.phase).toBe('DOCKED');
    expect(sim.attitudeErrorDeg).toBeLessThan(4.0);
    expect(sim.kosViolationsCount).toBe(0);
  });

  it('Constrained Receding-Horizon MPC docks safely under nonlinear J2 + Drag perturbations', () => {
    const pert = computeNonlinearPerturbations(
      [-20, -100, 15, 0, 0, 0],
      100,
      N_LEO,
      DEFAULT_PERTURBATIONS
    );
    // Differential drag must oppose +V-bar velocity
    expect(pert[1]).toBeLessThan(0);

    const sim = new RpodSimulation('vbar-docking', 'balanced', true, 421337, {
      controllerMode: 'mpc',
      perturbationsEnabled: true
    });

    sim.step(0.25);
    expect(sim.predictedHorizon.length).toBe(13); // 12-step horizon + current point

    for (let i = 0; i < 5200 && sim.phase !== 'DOCKED'; i++) {
      sim.step(0.25);
    }

    expect(sim.phase).toBe('DOCKED');
    expect(sim.kosViolationsCount).toBe(0);
    expect(sim.cumulativeDeltaVMs).toBeLessThan(20);
  });

  it('6-state MEKF estimates unknown gyroscope bias and tracks noisy Star Tracker attitude within 1 deg', () => {
    const sim = new RpodSimulation('tumbling-capture', 'balanced', true, 1337);
    const initialBiasErr = sim.mekf.biasErrorDegS(
      sim.attitudeSensors.trueGyroBiasRadS
    );

    for (let i = 0; i < 400; i++) {
      sim.step(0.25);
    }

    const finalBiasErr = sim.mekf.biasErrorDegS(
      sim.attitudeSensors.trueGyroBiasRadS
    );
    expect(finalBiasErr).toBeLessThan(initialBiasErr * 0.5);
    expect(sim.mekfErrorDeg).toBeLessThan(1.0);
  });

  it('survives a single-thruster braking failure (-Y1) via redundant PWM reallocation and docks with 0 KOS violations', () => {
    const sim = new RpodSimulation('vbar-docking', 'balanced', true, 421337);
    sim.setThrusterFault('-Y1', true);
    expect(sim.rcsBank.failedThrusterIds()).toEqual(['-Y1']);

    for (let i = 0; i < 5200 && sim.phase !== 'DOCKED'; i++) {
      sim.step(0.25);
    }

    expect(sim.phase).toBe('DOCKED');
    expect(sim.kosViolationsCount).toBe(0);
  });
});

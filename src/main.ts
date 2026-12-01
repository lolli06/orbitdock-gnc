import { DOCKING_PORT_Y_M, isInsideApproachCone } from './gnc/cwDynamics';
import { LqrProfileId } from './gnc/lqrController';
import { runMonteCarloCampaign } from './gnc/monteCarlo';
import {
  ControllerMode,
  RPOD_SCENARIOS,
  RpodScenarioId,
  RpodSimulation
} from './gnc/scenarios';
import { CameraMode, RpodScene } from './scene/RpodScene';
import { downloadTelemetryCsv } from './ui/exportCsv';
import {
  drawDualTelemetryChart,
  drawMonteCarloBullseye
} from './ui/telemetryCharts';

// 1. Initialize 3D LVLH Scene
const canvasContainer = document.getElementById('canvas-container') as HTMLElement;
const labelsLayer = document.getElementById('labels-layer') as HTMLElement;
const scene = new RpodScene(canvasContainer);

// 2. Simulation State
let activeScenarioId: RpodScenarioId = 'vbar-docking';
let activeLqrId: LqrProfileId = 'balanced';
let activeControllerMode: ControllerMode = 'lqr';
let noiseEnabled = true;
let perturbationsEnabled = true;
let isPlaying = true;
let speedMultiplier = 4.0;
let sim = new RpodSimulation(activeScenarioId, activeLqrId, noiseEnabled, 421337, {
  controllerMode: activeControllerMode,
  perturbationsEnabled
});

// 3. DOM Elements
const elScenarioDesc = document.getElementById('scenario-desc')!;
const elBadgePhase = document.getElementById('badge-phase')!;
const elBadgeKos = document.getElementById('badge-kos')!;
const elBadgeCone = document.getElementById('badge-cone')!;
const elBadgeLidar = document.getElementById('badge-lidar')!;
const elBadgeRcs = document.getElementById('badge-rcs')!;

const elTelTime = document.getElementById('tel-time')!;
const elTelPortDist = document.getElementById('tel-port-dist')!;
const elTelSpeed = document.getElementById('tel-speed')!;
const elTelThrust = document.getElementById('tel-thrust')!;
const elTelAttErr = document.getElementById('tel-att-err')!;
const elTelKfSigma = document.getElementById('tel-kf-sigma')!;
const elTelPlant = document.getElementById('tel-plant')!;

const elDv = document.getElementById('m-dv')!;
const elFuel = document.getElementById('m-fuel')!;
const elKosViol = document.getElementById('m-kos-viol')!;
const elKfErr = document.getElementById('m-kf-err')!;

const elPlayPause = document.getElementById('btn-play-pause') as HTMLButtonElement;
const elReset = document.getElementById('btn-reset') as HTMLButtonElement;
const elBlackout = document.getElementById('btn-blackout') as HTMLButtonElement;
const elThrusterFault = document.getElementById('btn-thruster-fault') as HTMLButtonElement;
const elExportCsv = document.getElementById('btn-export-csv') as HTMLButtonElement;
const elToggleNoise = document.getElementById('toggle-noise') as HTMLInputElement;
const elToggleJ2 = document.getElementById('toggle-j2') as HTMLInputElement;
const elSpeedSlider = document.getElementById('speed-slider') as HTMLInputElement;
const elSpeedValue = document.getElementById('speed-value')!;

const chartRange = document.getElementById('chart-range') as HTMLCanvasElement;
const chartCtrl = document.getElementById('chart-ctrl') as HTMLCanvasElement;

const elMcRunBtn = document.getElementById('btn-monte-carlo') as HTMLButtonElement;
const elMcResults = document.getElementById('mc-results')!;
const elMcBullseye = document.getElementById('chart-mc-bullseye') as HTMLCanvasElement;
const elMcSuccess = document.getElementById('mc-success')!;
const elMcKos = document.getElementById('mc-kos')!;
const elMcDv = document.getElementById('mc-dv')!;
const elMcErr = document.getElementById('mc-err')!;

function resetSimulation(): void {
  thrusterFaultActive = false;
  elThrusterFault.classList.remove('active');
  sim = new RpodSimulation(activeScenarioId, activeLqrId, noiseEnabled, 421337, {
    controllerMode: activeControllerMode,
    perturbationsEnabled
  });
  elScenarioDesc.textContent = RPOD_SCENARIOS[activeScenarioId].description;
  elTelPlant.textContent = perturbationsEnabled ? 'J2 + Drag' : 'CW Ideale';

  document.querySelectorAll<HTMLButtonElement>('.preset-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.scenario === activeScenarioId);
  });
  document.querySelectorAll<HTMLButtonElement>('.ctrl-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.ctrl === activeControllerMode);
  });
  document.querySelectorAll<HTMLButtonElement>('.lqr-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.lqr === activeLqrId);
  });
}

// Wire Events
document.querySelectorAll<HTMLButtonElement>('.ctrl-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    const mode = btn.dataset.ctrl as ControllerMode;
    if (mode) {
      activeControllerMode = mode;
      resetSimulation();
    }
  });
});

elToggleJ2.addEventListener('change', () => {
  perturbationsEnabled = elToggleJ2.checked;
  resetSimulation();
});
document.querySelectorAll<HTMLButtonElement>('.preset-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    const id = btn.dataset.scenario as RpodScenarioId;
    if (id && RPOD_SCENARIOS[id]) {
      activeScenarioId = id;
      resetSimulation();
    }
  });
});

document.querySelectorAll<HTMLButtonElement>('.lqr-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    const id = btn.dataset.lqr as LqrProfileId;
    if (id) {
      activeLqrId = id;
      resetSimulation();
    }
  });
});

document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const mode = btn.dataset.cam as CameraMode;
    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((b) =>
      b.classList.toggle('active', b === btn)
    );
    scene.setCameraMode(mode);
  });
});

elPlayPause.addEventListener('click', () => {
  isPlaying = !isPlaying;
  elPlayPause.textContent = isPlaying ? '❚❚ Pausa' : '▶ Avvia';
});

elReset.addEventListener('click', () => {
  resetSimulation();
});

elBlackout.addEventListener('click', () => {
  sim.triggerLidarBlackout(8.0);
});

let thrusterFaultActive = false;
elThrusterFault.addEventListener('click', () => {
  thrusterFaultActive = !thrusterFaultActive;
  sim.setThrusterFault('-Y1', thrusterFaultActive);
  elThrusterFault.classList.toggle('active', thrusterFaultActive);
});

elExportCsv.addEventListener('click', () => {
  downloadTelemetryCsv(sim);
});

elMcRunBtn.addEventListener('click', () => {
  elMcRunBtn.textContent = 'Calcolo...';
  elMcRunBtn.disabled = true;
  // Defer slightly so button updates before synchronous 50-run computation
  setTimeout(() => {
    const report = runMonteCarloCampaign(
      activeScenarioId,
      activeLqrId,
      50,
      9001,
      activeControllerMode,
      perturbationsEnabled
    );
    elMcResults.classList.remove('hidden');
    elMcSuccess.textContent = `${report.successCount}/${report.numRuns} (${report.successRatePct.toFixed(0)}%)`;
    elMcSuccess.className = `mono ${report.successRatePct === 100 ? 'emerald-text' : 'gold-text'}`;
    elMcKos.textContent = String(report.totalKosViolations);
    elMcKos.className = `mono ${report.totalKosViolations === 0 ? 'emerald-text' : 'red-text'}`;
    elMcDv.textContent = `${report.meanDeltaVMs.toFixed(1)} / ${report.p95DeltaVMs.toFixed(1)} m/s`;
    elMcErr.textContent = `${report.maxPortErrM.toFixed(2)} m`;
    drawMonteCarloBullseye(elMcBullseye, report);
    elMcRunBtn.textContent = '▶ Esegui 50 Run';
    elMcRunBtn.disabled = false;
  }, 16);
});

elToggleNoise.addEventListener('change', () => {
  noiseEnabled = elToggleNoise.checked;
  resetSimulation();
});

elSpeedSlider.addEventListener('input', () => {
  speedMultiplier = parseFloat(elSpeedSlider.value);
  elSpeedValue.textContent = `${speedMultiplier.toFixed(1)}x`;
});

// Projected 2D HUD labels
const labelEls = new Map<string, HTMLDivElement>();
function renderLabels(): void {
  const labels = scene.getProjectedLabels(sim);
  for (const lbl of labels) {
    let el = labelEls.get(lbl.id);
    if (!el) {
      el = document.createElement('div');
      el.className = 'scene-label';
      labelsLayer.appendChild(el);
      labelEls.set(lbl.id, el);
    }
    el.innerHTML = `<strong style="color:${lbl.color}">${lbl.text}</strong>${
      lbl.subtext ? `<span>${lbl.subtext}</span>` : ''
    }`;
    if (lbl.visible) {
      el.style.display = 'flex';
      el.style.left = `${lbl.x}px`;
      el.style.top = `${lbl.y}px`;
    } else {
      el.style.display = 'none';
    }
  }
}

// Initialize
resetSimulation();

let lastTs = performance.now();
let simAccumulator = 0;
const FIXED_DT = 0.25; // 4 Hz flight software GNC loop

function animate(now: number): void {
  requestAnimationFrame(animate);
  const dtReal = Math.max(0, Math.min(0.05, (now - lastTs) / 1000));
  lastTs = now;

  if (isPlaying && sim.phase !== 'DOCKED') {
    simAccumulator += dtReal * speedMultiplier;
    let steps = 0;
    while (simAccumulator >= FIXED_DT && steps < 16) {
      sim.step(FIXED_DT);
      simAccumulator -= FIXED_DT;
      steps++;
    }
  }

  scene.updateFrame(sim);
  renderLabels();

  // Update HUD & Metrics
  const [tx, ty, tz, tvx, tvy, tvz] = sim.trueState;
  const [ex, ey, ez] = sim.kalman.xHat;
  const portDist = Math.hypot(tx, ty - DOCKING_PORT_Y_M, tz);
  const speed = Math.hypot(tvx, tvy, tvz);
  const thrustNorm = Math.hypot(
    sim.lastControl[0],
    sim.lastControl[1],
    sim.lastControl[2]
  );
  const kfErr = Math.hypot(tx - ex, ty - ey, tz - ez);
  const inCone = isInsideApproachCone(tx, ty, tz, 0);

  elTelTime.textContent = `T+ ${sim.timeSec.toFixed(1)} s`;
  elTelPortDist.textContent = `${portDist.toFixed(2)} m`;
  elTelSpeed.textContent = `${speed.toFixed(2)} m/s`;
  elTelThrust.textContent = `${thrustNorm.toFixed(3)} m/s²`;
  elTelAttErr.textContent = `${sim.attitudeErrorDeg.toFixed(1)}°`;
  elTelKfSigma.textContent = `${sim.kalman.position3SigmaM().toFixed(2)} m`;

  elDv.textContent = `${sim.cumulativeDeltaVMs.toFixed(2)} m/s`;
  elFuel.textContent = `${sim.rcsFuelUsedKg().toFixed(2)} kg`;
  elKosViol.textContent = String(sim.kosViolationsCount);
  elKosViol.className = `metric-value mono ${sim.kosViolationsCount === 0 ? 'emerald-text' : 'red-text'}`;
  elKfErr.textContent = `${kfErr.toFixed(2)} m`;

  // Status badges
  elBadgePhase.textContent =
    sim.phase === 'DOCKED'
      ? '✓ SOFT CAPTURE DOCKED'
      : sim.phase.replace('_', ' ');
  elBadgePhase.className = `status-pill ${sim.phase === 'DOCKED' ? 'ok' : 'phase'}`;

  if (sim.kosViolationsCount > 0) {
    elBadgeKos.textContent = `KOS VIOLATION (${sim.kosViolationsCount})`;
    elBadgeKos.className = 'status-pill danger';
  } else if (sim.kosAvoidanceActive) {
    elBadgeKos.textContent = 'KOS 25m: AVOIDANCE ACTIVE';
    elBadgeKos.className = 'status-pill warn';
  } else {
    elBadgeKos.textContent = 'KOS 25m: CLEAR';
    elBadgeKos.className = 'status-pill ok';
  }

  elBadgeCone.textContent = inCone ? 'CONE ±15°: LOCKED' : 'CONE ±15°: OUTSIDE';
  elBadgeCone.className = `status-pill ${inCone ? 'ok' : 'muted'}`;

  const inBlackout = sim.isLidarBlackout();
  elBlackout.classList.toggle('active', inBlackout);
  if (inBlackout) {
    elBadgeLidar.textContent = `⚠ BLACKOUT (${sim.lidarBlackoutRemainingSec.toFixed(1)}s) · DEAD RECKONING`;
    elBadgeLidar.className = 'status-pill danger';
  } else {
    elBadgeLidar.textContent = noiseEnabled ? 'LIDAR: NOMINAL (KF)' : 'LIDAR: IDEAL';
    elBadgeLidar.className = 'status-pill ok';
  }

  const failedIds = sim.rcsBank.failedThrusterIds();
  if (failedIds.length > 0) {
    elBadgeRcs.textContent = `⚠ RCS: ${failedIds.join(',')} FAIL (REALLOC)`;
    elBadgeRcs.className = 'status-pill warn';
  } else {
    elBadgeRcs.textContent = 'RCS: 12/12 PWM OK';
    elBadgeRcs.className = 'status-pill ok';
  }

  // Update live 2D Canvas engineering charts
  drawDualTelemetryChart(
    chartRange,
    sim.telemetry,
    { getValue: (p) => p.portDistM, color: '#34d399', label: 'Range', unit: 'm' },
    { getValue: (p) => p.closingSpeedMs, color: '#22d3ee', label: 'Vel', unit: 'm/s' }
  );

  drawDualTelemetryChart(
    chartCtrl,
    sim.telemetry,
    { getValue: (p) => p.thrustNormMs2, color: '#38bdf8', label: '‖u‖', unit: 'm/s²' },
    { getValue: (p) => p.kalmanPosErrM, color: '#fbbf24', label: 'KF Err', unit: 'm' }
  );
}

requestAnimationFrame(animate);

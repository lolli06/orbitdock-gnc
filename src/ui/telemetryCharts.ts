import { MonteCarloReport } from '../gnc/monteCarlo';
import { TelemetryPoint } from '../gnc/scenarios';

/**
 * Lightweight, zero-dependency 2D Canvas sparkline/engineering chart renderer
 * for live GNC telemetry (Range, Closing Speed, Thrust, Kalman Error).
 */
export function drawDualTelemetryChart(
  canvas: HTMLCanvasElement,
  data: TelemetryPoint[],
  seriesA: {
    getValue: (p: TelemetryPoint) => number;
    color: string;
    label: string;
    unit: string;
  },
  seriesB: {
    getValue: (p: TelemetryPoint) => number;
    color: string;
    label: string;
    unit: string;
  }
): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth || 320;
  const h = canvas.clientHeight || 105;
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
    canvas.width = w * dpr;
    canvas.height = h * dpr;
  }

  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  ctx.save();
  ctx.scale(dpr, dpr);

  // Background
  ctx.fillStyle = 'rgba(7, 13, 28, 0.9)';
  ctx.fillRect(0, 0, w, h);

  const padL = 8;
  const padR = 8;
  const padT = 20;
  const padB = 14;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;

  // Horizontal grid lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.12)';
  ctx.lineWidth = 1;
  for (let i = 0; i <= 3; i++) {
    const y = padT + (plotH * i) / 3;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(w - padR, y);
    ctx.stroke();
  }

  if (data.length >= 2) {
    const maxA = Math.max(1e-3, ...data.map(seriesA.getValue)) * 1.1;
    const maxB = Math.max(1e-3, ...data.map(seriesB.getValue)) * 1.1;
    const tMax = Math.max(1, data[data.length - 1].t);

    const drawLine = (
      getter: (p: TelemetryPoint) => number,
      maxVal: number,
      color: string
    ) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.7;
      ctx.beginPath();
      for (let i = 0; i < data.length; i++) {
        const x = padL + (data[i].t / tMax) * plotW;
        const y = padT + plotH - (getter(data[i]) / maxVal) * plotH;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    };

    drawLine(seriesB.getValue, maxB, seriesB.color);
    drawLine(seriesA.getValue, maxA, seriesA.color);
  }

  // Top legend with latest live values
  const last = data[data.length - 1];
  const valA = last ? seriesA.getValue(last).toFixed(2) : '0.00';
  const valB = last ? seriesB.getValue(last).toFixed(2) : '0.00';

  ctx.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = seriesA.color;
  ctx.fillText(`● ${seriesA.label}: ${valA} ${seriesA.unit}`, padL, 12);

  ctx.fillStyle = seriesB.color;
  const textB = `● ${seriesB.label}: ${valB} ${seriesB.unit}`;
  const widthB = ctx.measureText(textB).width;
  ctx.fillText(textB, w - padR - widthB, 12);

  ctx.restore();
}

/**
 * Draws a 2D Docking Collar Bullseye Scatter Plot showing final (R-bar, H-bar)
 * contact dispersion across all Monte Carlo runs relative to the 0.25m capture ring.
 */
export function drawMonteCarloBullseye(
  canvas: HTMLCanvasElement,
  report: MonteCarloReport
): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth || 120;
  const h = canvas.clientHeight || 120;
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
    canvas.width = w * dpr;
    canvas.height = h * dpr;
  }

  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  ctx.save();
  ctx.scale(dpr, dpr);

  ctx.fillStyle = 'rgba(7, 13, 28, 0.95)';
  ctx.fillRect(0, 0, w, h);

  const cx = w / 2;
  const cy = h / 2;
  const maxR = Math.min(w, h) * 0.42;
  const scaleRadiusM = 0.3; // outer ring = 0.30 m

  // Crosshairs
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.16)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(cx - maxR, cy);
  ctx.lineTo(cx + maxR, cy);
  ctx.moveTo(cx, cy - maxR);
  ctx.lineTo(cx, cy + maxR);
  ctx.stroke();

  // Rings: 0.10m, 0.20m, 0.25m capture collar (emerald)
  const rings: [number, string][] = [
    [0.1, 'rgba(148, 163, 184, 0.2)'],
    [0.2, 'rgba(148, 163, 184, 0.2)'],
    [0.25, 'rgba(52, 211, 153, 0.65)']
  ];
  for (const [rm, color] of rings) {
    ctx.strokeStyle = color;
    ctx.lineWidth = rm === 0.25 ? 1.4 : 1;
    ctx.beginPath();
    ctx.arc(cx, cy, (rm / scaleRadiusM) * maxR, 0, Math.PI * 2);
    ctx.stroke();
  }

  // Plot each run's final contact point
  for (const run of report.runs) {
    const px = cx + (run.finalZ / scaleRadiusM) * maxR;
    const py = cy - (run.finalX / scaleRadiusM) * maxR;
    ctx.fillStyle = !run.docked
      ? '#f87171'
      : run.blackoutInjected
        ? '#fbbf24'
        : '#34d399';
    ctx.beginPath();
    ctx.arc(px, py, 2.3, 0, Math.PI * 2);
    ctx.fill();
  }

  ctx.font = '600 9px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = '#94a3b8';
  ctx.fillText('0.25m collar', 5, h - 5);

  ctx.restore();
}

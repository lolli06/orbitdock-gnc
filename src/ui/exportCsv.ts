import { RpodSimulation } from '../gnc/scenarios';

/**
 * Exports full flight telemetry to a downloadable CSV file for MATLAB / Python analysis.
 */
export function downloadTelemetryCsv(sim: RpodSimulation): void {
  const header = [
    'time_s',
    'range_m',
    'port_dist_m',
    'closing_speed_ms',
    'thrust_norm_ms2',
    'kalman_pos_err_m',
    'raw_lidar_err_m',
    'attitude_err_deg',
    'mekf_err_deg',
    'delta_v_ms'
  ].join(',');

  const rows = sim.telemetry.map((p) =>
    [
      p.t.toFixed(2),
      p.rangeM.toFixed(4),
      p.portDistM.toFixed(4),
      p.closingSpeedMs.toFixed(4),
      p.thrustNormMs2.toFixed(5),
      p.kalmanPosErrM.toFixed(4),
      p.rawPosErrM.toFixed(4),
      p.attitudeErrDeg.toFixed(3),
      p.mekfErrDeg.toFixed(3),
      p.deltaVMs.toFixed(4)
    ].join(',')
  );

  const csv = [header, ...rows].join('\n');
  const blob = new Blob([csv], { type: 'text/csv;charset=utf-8;' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `orbitdock_${sim.scenario.id}_${sim.controllerMode}.csv`;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

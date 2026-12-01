/**
 * 12-Thruster Redundant RCS Bank with Pulse-Width Modulation (PWM) Quantization
 * and Fault-Tolerant Reallocation.
 *
 * Each axis (+X, -X, +Y, -Y, +Z, -Z) has 2 redundant thrusters (A & B).
 * If one thruster fails (e.g. -Y1 braking nozzle failure), the allocator
 * redistributes demand to the healthy redundant nozzle up to its individual
 * authority limit, modeling Minimum Impulse Bit (MIB) PWM deadband.
 */

import { Vec3 } from './cwDynamics';

export interface RcsThruster {
  id: string;
  axis: 0 | 1 | 2;
  sign: 1 | -1;
  maxAccelMs2: number;
  healthy: boolean;
  dutyCycle: number; // 0..1 PWM duty cycle
}

export class RedundantRcsBank {
  public thrusters: RcsThruster[];
  /** Minimum Impulse Bit (PWM deadband threshold) */
  public minDutyCycle: number = 0.025;

  constructor(maxAxisAccelMs2: number = 0.16) {
    // Each single nozzle provides 65% of nominal axis authority (so 2 healthy = 130%,
    // 1 failed = 65% surviving authority for fault-tolerant docking!)
    const nozzleMax = maxAxisAccelMs2 * 0.65;
    const defs: [string, 0 | 1 | 2, 1 | -1][] = [
      ['+X1', 0, 1], ['+X2', 0, 1],
      ['-X1', 0, -1], ['-X2', 0, -1],
      ['+Y1', 1, 1], ['+Y2', 1, 1],
      ['-Y1', 1, -1], ['-Y2', 1, -1],
      ['+Z1', 2, 1], ['+Z2', 2, 1],
      ['-Z1', 2, -1], ['-Z2', 2, -1]
    ];

    this.thrusters = defs.map(([id, axis, sign]) => ({
      id,
      axis,
      sign,
      maxAccelMs2: nozzleMax,
      healthy: true,
      dutyCycle: 0
    }));
  }

  public setThrusterHealth(id: string, healthy: boolean): void {
    const t = this.thrusters.find((n) => n.id === id);
    if (t) t.healthy = healthy;
  }

  public failedThrusterIds(): string[] {
    return this.thrusters.filter((t) => !t.healthy).map((t) => t.id);
  }

  /**
   * Allocates commanded 3-axis acceleration across healthy redundant nozzles
   * with PWM quantization (5% resolution + MIB deadband) and returns actual
   * realized acceleration [m/s^2].
   */
  public allocate(cmdAccel: Vec3, efficiencyScale: number = 1.0): Vec3 {
    // Reset all duty cycles
    for (const t of this.thrusters) t.dutyCycle = 0;

    const realized: Vec3 = [0, 0, 0];

    for (let axis = 0 as 0 | 1 | 2; axis < 3; axis = (axis + 1) as 0 | 1 | 2) {
      const val = cmdAccel[axis];
      if (Math.abs(val) < 1e-4) continue;
      const sign: 1 | -1 = val >= 0 ? 1 : -1;
      const demand = Math.abs(val);

      const activeNozzles = this.thrusters.filter(
        (t) => t.axis === axis && t.sign === sign && t.healthy
      );
      if (activeNozzles.length === 0) continue;

      const totalCap = activeNozzles.reduce((s, t) => s + t.maxAccelMs2, 0);
      const rawDuty = Math.min(1.0, demand / Math.max(1e-6, totalCap));

      // PWM Minimum Impulse Bit deadband + 20-level quantization (50 ms pulse resolution at 1 Hz)
      const quantizedDuty =
        rawDuty < this.minDutyCycle ? 0 : Math.round(rawDuty * 20) / 20;

      let axisAccel = 0;
      for (const nozzle of activeNozzles) {
        nozzle.dutyCycle = quantizedDuty;
        axisAccel += quantizedDuty * nozzle.maxAccelMs2 * efficiencyScale;
      }
      realized[axis] = sign * axisAccel;
    }

    return realized;
  }
}

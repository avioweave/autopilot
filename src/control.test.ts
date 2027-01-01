import { describe, expect, it } from 'vitest';
import {
  AirspeedHold,
  AltitudeHold,
  GlideslopeHold,
  HeadingHold,
  HoldingPatternHold,
  PidController,
  clamp,
  wrapHeadingErrorDeg,
} from './control.ts';

// ---------------------------------------------------------------------------
// Simple simulated dynamics ("plants") standing in for the sim's real flight
// physics. Each is a minimal first-order (or first-order + integrator)
// model: just enough to prove a hold mode's command loop actually converges
// and stays stable, without needing the real physics engine.
// ---------------------------------------------------------------------------

/** Heading plant: commanded bank -> turn rate (coordinated-turn style) with
 * a first-order lag on bank response, then heading integrates turn rate. */
function simulateHeadingPlant(
  hold: HeadingHold,
  initialHeadingDeg: number,
  targetHeadingDeg: number,
  seconds: number,
  dt = 0.1,
) {
  let heading = initialHeadingDeg;
  let actualBank = 0;
  const bankLagTau = 1.5; // seconds
  const turnRatePerDegBank = 0.15; // deg/sec turn rate per deg of bank
  const history: { t: number; heading: number; bank: number }[] = [];
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    const commandedBank = hold.update(targetHeadingDeg, heading, dt);
    actualBank += ((commandedBank - actualBank) / bankLagTau) * dt;
    const turnRate = actualBank * turnRatePerDegBank;
    heading = (((heading + turnRate * dt) % 360) + 360) % 360;
    history.push({ t: i * dt, heading, bank: actualBank });
  }
  return history;
}

/** Altitude plant: commanded vertical speed -> actual climb rate (first
 * order lag), altitude integrates climb rate. */
function simulateAltitudePlant(
  hold: AltitudeHold,
  initialAltitudeFt: number,
  targetAltitudeFt: number,
  seconds: number,
  dt = 0.2,
) {
  let altitude = initialAltitudeFt;
  let actualVs = 0; // ft/min
  const vsLagTau = 4; // seconds
  const history: { t: number; altitude: number; vs: number }[] = [];
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    const commandedVs = hold.update(targetAltitudeFt, altitude, dt);
    actualVs += ((commandedVs - actualVs) / vsLagTau) * dt;
    altitude += (actualVs / 60) * dt; // ft/min -> ft/sec
    history.push({ t: i * dt, altitude, vs: actualVs });
  }
  return history;
}

/** Airspeed plant: commanded throttle -> equilibrium airspeed with
 * first-order lag (simple drag model). */
function simulateAirspeedPlant(
  hold: AirspeedHold,
  initialAirspeedKt: number,
  targetAirspeedKt: number,
  seconds: number,
  dt = 0.2,
) {
  let airspeed = initialAirspeedKt;
  const speedLagTau = 8; // seconds
  // Throttle 0..1 maps linearly to an equilibrium airspeed 60..160kt.
  const equilibriumForThrottle = (throttle: number) => 60 + throttle * 100;
  const history: { t: number; airspeed: number; throttle: number }[] = [];
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    const throttle = hold.update(targetAirspeedKt, airspeed, dt);
    const equilibrium = equilibriumForThrottle(throttle);
    airspeed += ((equilibrium - airspeed) / speedLagTau) * dt;
    history.push({ t: i * dt, airspeed, throttle });
  }
  return history;
}

/** Glideslope plant: bank/vertical-speed commands reduce lateral/vertical
 * deviation proportionally as the aircraft closes on the beam. */
function simulateGlideslopePlant(
  hold: GlideslopeHold,
  initialLocDeg: number,
  initialGsDeg: number,
  seconds: number,
  dt = 0.2,
) {
  let locDev = initialLocDeg;
  let gsDev = initialGsDeg;
  let bankActual = 0;
  let vsActual = 0;
  const bankLagTau = 1.5;
  const vsLagTau = 3;
  // Bank/vertical-speed effect on deviation is a simplified proportional
  // reduction (closing the beam), tuned so the loop is testable in
  // simulated seconds rather than real approach minutes.
  const history: { t: number; locDev: number; gsDev: number; captured: boolean }[] = [];
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    const cmd = hold.update({ localizerDeviationDeg: locDev, glideslopeDeviationDeg: gsDev }, dt);
    bankActual += ((cmd.bankDeg - bankActual) / bankLagTau) * dt;
    vsActual += ((cmd.verticalSpeedFpm - vsActual) / vsLagTau) * dt;
    locDev += bankActual * 0.004 * dt;
    gsDev += vsActual * 0.00006 * dt;
    history.push({ t: i * dt, locDev, gsDev, captured: cmd.captured });
  }
  return history;
}

describe('PidController', () => {
  it('throws on non-positive dt', () => {
    const pid = new PidController({ kp: 1, ki: 0, kd: 0, outMin: -1, outMax: 1 });
    expect(() => pid.step(1, 0)).toThrow(RangeError);
    expect(() => pid.step(1, -1)).toThrow(RangeError);
  });

  it('clamps output to [outMin, outMax] and reports saturation', () => {
    const pid = new PidController({ kp: 10, ki: 0, kd: 0, outMin: -5, outMax: 5 });
    const result = pid.step(100, 1);
    expect(result.output).toBe(5);
    expect(result.saturated).toBe(true);
  });

  it('anti-windup: integral does not grow unbounded while saturated', () => {
    const pid = new PidController({ kp: 1, ki: 1, kd: 0, outMin: -1, outMax: 1, integralLimit: 1 });
    for (let i = 0; i < 1000; i++) pid.step(100, 1);
    const result = pid.step(100, 1);
    expect(result.output).toBe(1);
    expect(Number.isFinite(result.integral)).toBe(true);
    expect(Math.abs(result.integral)).toBeLessThanOrEqual(1 + 1e-9);
  });

  it('reset clears accumulated state', () => {
    const pid = new PidController({ kp: 1, ki: 1, kd: 1, outMin: -100, outMax: 100 });
    pid.step(10, 1, 5);
    pid.step(10, 1, 10);
    pid.reset();
    const fresh = new PidController({ kp: 1, ki: 1, kd: 1, outMin: -100, outMax: 100 });
    expect(pid.step(10, 1, 15)).toEqual(fresh.step(10, 1, 15));
  });
});

describe('wrapHeadingErrorDeg', () => {
  it('returns the shortest signed turn', () => {
    expect(wrapHeadingErrorDeg(350, 10)).toBeCloseTo(-20);
    expect(wrapHeadingErrorDeg(10, 350)).toBeCloseTo(20);
    expect(wrapHeadingErrorDeg(180, 0)).toBeCloseTo(180);
    expect(wrapHeadingErrorDeg(0, 0)).toBeCloseTo(0);
  });
});

describe('clamp', () => {
  it('clamps within range', () => {
    expect(clamp(5, 0, 10)).toBe(5);
    expect(clamp(-5, 0, 10)).toBe(0);
    expect(clamp(15, 0, 10)).toBe(10);
  });
});

describe('HeadingHold convergence', () => {
  it.each([
    [0, 90],
    [350, 10],
    [180, 0],
    [45, 225],
  ])('converges from %i to %i within tolerance and stays stable', (initial, target) => {
    const hold = new HeadingHold();
    const history = simulateHeadingPlant(hold, initial, target, 150);
    const tail = history.slice(-20);
    for (const point of tail) {
      const err = Math.abs(wrapHeadingErrorDeg(target, point.heading));
      expect(err).toBeLessThan(2.5);
    }
    // Stability: bank angle never exceeds the configured limit.
    for (const point of history) {
      expect(Math.abs(point.bank)).toBeLessThanOrEqual(hold.maxBankDeg + 1e-6);
    }
  });

  it('does not oscillate with growing amplitude (bounded-input bounded-output)', () => {
    const hold = new HeadingHold();
    const history = simulateHeadingPlant(hold, 0, 90, 120);
    const late = history.slice(-100).map((p) => Math.abs(wrapHeadingErrorDeg(90, p.heading)));
    const early = history.slice(100, 200).map((p) => Math.abs(wrapHeadingErrorDeg(90, p.heading)));
    expect(Math.max(...late)).toBeLessThanOrEqual(Math.max(...early) + 0.5);
  });
});

describe('AltitudeHold convergence', () => {
  it.each([
    [3000, 4000],
    [8000, 5000],
    [0, 1000],
  ])('converges from %i ft to %i ft within tolerance', (initial, target) => {
    const hold = new AltitudeHold();
    const history = simulateAltitudePlant(hold, initial, target, 300);
    const tail = history.slice(-20);
    for (const point of tail) {
      expect(Math.abs(point.altitude - target)).toBeLessThan(15);
    }
  });

  it('respects the configured max vertical speed', () => {
    const hold = new AltitudeHold({ maxVerticalSpeedFpm: 500 });
    const history = simulateAltitudePlant(hold, 0, 10000, 60);
    for (const point of history) {
      expect(Math.abs(point.vs)).toBeLessThanOrEqual(500 + 1e-6);
    }
  });
});

describe('AirspeedHold convergence', () => {
  it.each([
    [100, 120],
    [140, 90],
  ])('converges from %i kt to %i kt within tolerance', (initial, target) => {
    const hold = new AirspeedHold();
    const history = simulateAirspeedPlant(hold, initial, target, 120);
    const tail = history.slice(-20);
    for (const point of tail) {
      expect(Math.abs(point.airspeed - target)).toBeLessThan(2);
    }
  });

  it('keeps throttle within [minThrottle, maxThrottle]', () => {
    const hold = new AirspeedHold();
    const history = simulateAirspeedPlant(hold, 60, 160, 60);
    for (const point of history) {
      expect(point.throttle).toBeGreaterThanOrEqual(0);
      expect(point.throttle).toBeLessThanOrEqual(1);
    }
  });
});

describe('GlideslopeHold intercept', () => {
  it('captures the beam (localizer + glideslope) within tolerance and stays captured', () => {
    const hold = new GlideslopeHold();
    const history = simulateGlideslopePlant(hold, 3, 2, 400);
    const firstCapturedIndex = history.findIndex((p) => p.captured);
    expect(firstCapturedIndex).toBeGreaterThan(-1);
    // Once captured, stays within a slightly looser "on the beam" band —
    // proves stability, not just a single instant of zero-crossing.
    for (const point of history.slice(firstCapturedIndex)) {
      expect(Math.abs(point.locDev)).toBeLessThan(hold.captureToleranceDeg * 4);
      expect(Math.abs(point.gsDev)).toBeLessThan(hold.captureToleranceDeg * 4);
    }
  });

  it('reduces deviation monotonically in the broad trend (no divergence)', () => {
    const hold = new GlideslopeHold();
    const history = simulateGlideslopePlant(hold, 4, 3, 400);
    const earlyAbsLoc = Math.abs(history[50]!.locDev);
    const lateAbsLoc = Math.abs(history[history.length - 1]!.locDev);
    expect(lateAbsLoc).toBeLessThan(earlyAbsLoc);
    const earlyAbsGs = Math.abs(history[50]!.gsDev);
    const lateAbsGs = Math.abs(history[history.length - 1]!.gsDev);
    expect(lateAbsGs).toBeLessThan(earlyAbsGs);
  });
});

describe('HoldingPatternHold', () => {
  /** Simple plant: commanded bank -> heading, same style as simulateHeadingPlant. */
  function flyHold(hold: HoldingPatternHold, initialHeadingDeg: number, seconds: number, dt = 0.5) {
    let heading = initialHeadingDeg;
    let actualBank = 0;
    const bankLagTau = 1.5;
    const turnRatePerDegBank = 0.15;
    const legs: string[] = [];
    const banks: number[] = [];
    const steps = Math.round(seconds / dt);
    for (let i = 0; i < steps; i++) {
      const cmd = hold.update(heading, dt);
      actualBank += ((cmd.bankDeg - actualBank) / bankLagTau) * dt;
      heading = (((heading + actualBank * turnRatePerDegBank * dt) % 360) + 360) % 360;
      legs.push(cmd.leg);
      banks.push(cmd.bankDeg);
    }
    return { legs, banks, hold };
  }

  it('starts by turning outbound, away from the inbound course', () => {
    const hold = new HoldingPatternHold({ inboundCourseDeg: 90 });
    expect(hold.getLeg()).toBe('outboundTurn');
    expect(hold.outboundCourseDeg).toBe(270);
  });

  it('turns right by default (positive bank while turning)', () => {
    const hold = new HoldingPatternHold({ inboundCourseDeg: 90, legDurationSec: 10 });
    const { banks } = flyHold(hold, 90, 5);
    expect(banks.some((b) => b > 0)).toBe(true);
    expect(banks.every((b) => b >= -1e-9)).toBe(true);
  });

  it('turns left when configured, and never exceeds maxBankDeg', () => {
    const hold = new HoldingPatternHold({ inboundCourseDeg: 90, turnDirection: 'left', maxBankDeg: 20 });
    const { banks } = flyHold(hold, 90, 20);
    expect(banks.some((b) => b < 0)).toBe(true);
    expect(banks.every((b) => b <= 1e-9)).toBe(true);
    for (const b of banks) expect(Math.abs(b)).toBeLessThanOrEqual(20 + 1e-6);
  });

  it('cycles outboundTurn -> outbound -> inboundTurn -> inbound and counts a completed lap', () => {
    const hold = new HoldingPatternHold({ inboundCourseDeg: 90, legDurationSec: 20 });
    const { legs } = flyHold(hold, 90, 240, 0.5);
    const seen = new Set(legs);
    expect(seen.has('outboundTurn')).toBe(true);
    expect(seen.has('outbound')).toBe(true);
    expect(seen.has('inboundTurn')).toBe(true);
    expect(seen.has('inbound')).toBe(true);
    expect(hold.getLapsCompleted()).toBeGreaterThanOrEqual(1);
  });

  it('reset returns to the initial outboundTurn leg with zero laps', () => {
    const hold = new HoldingPatternHold({ inboundCourseDeg: 90, legDurationSec: 10 });
    flyHold(hold, 90, 120, 0.5);
    expect(hold.getLapsCompleted()).toBeGreaterThan(0);
    hold.reset();
    expect(hold.getLeg()).toBe('outboundTurn');
    expect(hold.getLapsCompleted()).toBe(0);
  });
});

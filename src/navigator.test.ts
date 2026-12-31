import { describe, expect, it } from 'vitest';
import { wrapHeadingErrorDeg } from './control.ts';
import { Navigator, type AircraftState, type FlightPlan } from './navigator.ts';

/**
 * A minimal end-to-end aircraft simulation driven entirely by the
 * navigator's commands, reusing the same style of simple first-order
 * dynamics as control.test.ts, extended with distance-traveled and (once
 * on approach) a simplified localizer/glideslope deviation model.
 */
function simulateFlight(plan: FlightPlan, seconds: number, dt = 1) {
  const nav = new Navigator(plan);
  const state: AircraftState = {
    headingDeg: plan.waypoints[0]!.headingDeg,
    altitudeFt: 0,
    airspeedKt: 0,
    distanceTraveledNm: 0,
    localizerDeviationDeg: 6,
    glideslopeDeviationDeg: 4,
  };
  let bankActual = 0;
  let vsActual = 0;
  let localizerBankActual = 0;
  const history: Array<{ t: number; phase: string; state: AircraftState }> = [];
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    const cmd = nav.update(state, dt);

    bankActual += ((cmd.bankDeg - bankActual) / 1.5) * dt;
    vsActual += ((cmd.verticalSpeedFpm - vsActual) / 4) * dt;
    state.airspeedKt += ((cmd.throttle * 160 - state.airspeedKt) / 8) * dt;

    if (cmd.phase === 'approach') {
      localizerBankActual += ((cmd.bankDeg - localizerBankActual) / 1.5) * dt;
      state.localizerDeviationDeg = (state.localizerDeviationDeg ?? 0) + localizerBankActual * 0.01 * dt;
      state.glideslopeDeviationDeg = (state.glideslopeDeviationDeg ?? 0) + vsActual * 0.0003 * dt;
    } else {
      state.headingDeg = (((state.headingDeg + bankActual * 0.15 * dt) % 360) + 360) % 360;
      state.altitudeFt += (vsActual / 60) * dt;
    }

    state.distanceTraveledNm += (state.airspeedKt / 3600) * dt;
    history.push({ t: i * dt, phase: cmd.phase, state: { ...state } });
  }
  return { nav, history };
}

const basicPlan: FlightPlan = {
  waypoints: [
    { id: 'DEP', headingDeg: 90, altitudeFt: 5000, airspeedKt: 140, distanceNm: 10 },
    { id: 'CRZ1', headingDeg: 90, altitudeFt: 5000, airspeedKt: 150, distanceNm: 30 },
    { id: 'TOD', headingDeg: 90, altitudeFt: 1500, airspeedKt: 110, distanceNm: 15 },
  ],
  approach: { courseDeg: 90, thresholdAltitudeFt: 0 },
};

describe('Navigator phase sequencing', () => {
  it('starts in climb', () => {
    const nav = new Navigator(basicPlan);
    expect(nav.getPhase()).toBe('climb');
  });

  it('flies the full climb -> cruise -> descend -> approach -> complete sequence', () => {
    const { history } = simulateFlight(basicPlan, 3600, 1);
    const phasesSeen = new Set(history.map((h) => h.phase));
    expect(phasesSeen.has('climb')).toBe(true);
    expect(phasesSeen.has('cruise')).toBe(true);
    expect(phasesSeen.has('descend')).toBe(true);
    expect(phasesSeen.has('approach')).toBe(true);
    expect(phasesSeen.has('complete')).toBe(true);

    // Phases must appear in this relative order (no going back from a
    // later phase to an earlier one).
    const order: string[] = [];
    for (const point of history) {
      if (order[order.length - 1] !== point.phase) order.push(point.phase);
    }
    const expectedOrder = ['climb', 'cruise', 'descend', 'approach', 'complete'];
    // order may skip a phase (e.g. no 'descend' if altitude profile is flat)
    // but may never appear out of relative sequence.
    let cursor = -1;
    for (const phase of order) {
      const idx = expectedOrder.indexOf(phase);
      expect(idx).toBeGreaterThan(cursor);
      cursor = idx;
    }
  });

  it('climbs toward the first waypoint altitude before leveling off', () => {
    const { history } = simulateFlight(basicPlan, 600, 1);
    const climbSamples = history.filter((h) => h.phase === 'climb');
    expect(climbSamples.length).toBeGreaterThan(0);
    const lastClimb = climbSamples[climbSamples.length - 1]!;
    expect(lastClimb.state.altitudeFt).toBeGreaterThan(0);
  });

  it('reaches cruise altitude within tolerance during the cruise phase', () => {
    const { history } = simulateFlight(basicPlan, 1800, 1);
    const cruiseSamples = history.filter((h) => h.phase === 'cruise');
    expect(cruiseSamples.length).toBeGreaterThan(0);
    const lateCruise = cruiseSamples.slice(-20);
    for (const point of lateCruise) {
      expect(Math.abs(point.state.altitudeFt - 5000)).toBeLessThan(100);
    }
  });

  it('descends toward the final waypoint altitude before approach', () => {
    const { history } = simulateFlight(basicPlan, 3000, 1);
    const descendSamples = history.filter((h) => h.phase === 'descend');
    expect(descendSamples.length).toBeGreaterThan(0);
    const first = descendSamples[0]!;
    const last = descendSamples[descendSamples.length - 1]!;
    expect(last.state.altitudeFt).toBeLessThan(first.state.altitudeFt + 1e-6);
  });

  it('captures the approach beam and completes the flight', () => {
    const { history } = simulateFlight(basicPlan, 3600, 1);
    const approachSamples = history.filter((h) => h.phase === 'approach');
    expect(approachSamples.length).toBeGreaterThan(0);
    const lastApproach = approachSamples[approachSamples.length - 1]!;
    expect(Math.abs(lastApproach.state.localizerDeviationDeg ?? 99)).toBeLessThan(1);
    expect(Math.abs(lastApproach.state.glideslopeDeviationDeg ?? 99)).toBeLessThan(1);
    expect(history[history.length - 1]!.phase).toBe('complete');
  });

  it('holds heading toward the active waypoint during climb/cruise/descend', () => {
    const { history } = simulateFlight(basicPlan, 600, 1);
    const enroute = history.filter((h) => h.phase !== 'approach' && h.phase !== 'complete');
    const tail = enroute.slice(-20);
    for (const point of tail) {
      expect(Math.abs(wrapHeadingErrorDeg(90, point.state.headingDeg))).toBeLessThan(5);
    }
  });

  it('throws for an empty flight plan', () => {
    expect(() => new Navigator({ waypoints: [], approach: { courseDeg: 0, thresholdAltitudeFt: 0 } })).toThrow(
      RangeError,
    );
  });
});

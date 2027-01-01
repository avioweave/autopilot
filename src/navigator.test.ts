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

describe('Navigator ATC-directed holding', () => {
  it('requestHold switches phase to hold and resumes the prior phase after the requested laps', () => {
    const nav = new Navigator(basicPlan);
    const state: AircraftState = { headingDeg: 90, altitudeFt: 3000, airspeedKt: 140, distanceTraveledNm: 0 };
    nav.update(state, 1); // establish 'climb' phase
    expect(nav.getPhase()).toBe('climb');

    nav.requestHold({ inboundCourseDeg: 90, legDurationSec: 10 }, state);
    expect(nav.getPhase()).toBe('hold');

    let bankActual = 0;
    let vsActual = 0;
    let sawResumed = false;
    for (let i = 0; i < 2000 && !sawResumed; i++) {
      const cmd = nav.update(state, 1);
      bankActual += (cmd.bankDeg - bankActual) / 1.5;
      vsActual += (cmd.verticalSpeedFpm - vsActual) / 4;
      state.headingDeg = (((state.headingDeg + bankActual * 0.15) % 360) + 360) % 360;
      state.altitudeFt += vsActual / 60;
      if (cmd.phase !== 'hold') sawResumed = true;
    }
    expect(sawResumed).toBe(true);
    expect(nav.getPhase()).toBe('climb');
  });

  it('is a no-op once the flight has completed', () => {
    const { nav } = simulateFlight(basicPlan, 3600, 1);
    expect(nav.getPhase()).toBe('complete');
    nav.requestHold({ inboundCourseDeg: 90 }, { altitudeFt: 3000 });
    expect(nav.getPhase()).toBe('complete');
  });
});

describe('Navigator missed approach', () => {
  /** A plan with a very short final-approach leg so the distance threshold
   * is reached before GlideslopeHold can converge from a large initial
   * deviation -- forcing a genuine missed approach rather than a normal
   * landing. */
  const tightPlan: FlightPlan = {
    waypoints: [{ id: 'DEP', headingDeg: 90, altitudeFt: 3000, airspeedKt: 140, distanceNm: 5 }],
    approach: { courseDeg: 90, thresholdAltitudeFt: 0 },
  };

  function simulateMissedApproach(plan: FlightPlan, seconds: number, options?: ConstructorParameters<typeof Navigator>[2]) {
    const nav = new Navigator(plan, 0.3, options);
    const state: AircraftState = {
      headingDeg: 90,
      altitudeFt: 3000,
      airspeedKt: 140,
      distanceTraveledNm: 0,
      localizerDeviationDeg: 15, // large deviation the beam can't capture in one short leg
      glideslopeDeviationDeg: 15,
    };
    let bankActual = 0;
    let vsActual = 0;
    const history: Array<{ phase: string; state: AircraftState }> = [];
    for (let i = 0; i < seconds; i++) {
      const cmd = nav.update(state, 1);
      bankActual += (cmd.bankDeg - bankActual) / 1.5;
      vsActual += (cmd.verticalSpeedFpm - vsActual) / 4;
      state.airspeedKt += (cmd.throttle * 160 - state.airspeedKt) / 8;
      if (cmd.phase === 'approach') {
        state.localizerDeviationDeg = (state.localizerDeviationDeg ?? 0) + bankActual * 0.001;
        state.glideslopeDeviationDeg = (state.glideslopeDeviationDeg ?? 0) + vsActual * 0.00003;
      } else {
        state.headingDeg = (((state.headingDeg + bankActual * 0.15) % 360) + 360) % 360;
      }
      state.altitudeFt = Math.max(0, state.altitudeFt + vsActual / 60);
      state.distanceTraveledNm += state.airspeedKt / 3600;
      history.push({ phase: cmd.phase, state: { ...state } });
    }
    return { nav, history };
  }

  it('goes missed, climbs to the missed-approach altitude, holds, then re-attempts the approach', () => {
    const { history } = simulateMissedApproach(tightPlan, 1800, { missedApproachAltitudeFt: 4000, maxApproachAttempts: 1 });
    const phasesSeen = new Set(history.map((h) => h.phase));
    expect(phasesSeen.has('missed-approach')).toBe(true);
    expect(phasesSeen.has('hold')).toBe(true);
    // Re-enters approach a second time after the hold.
    const approachRuns: number[] = [];
    let wasApproach = false;
    for (const h of history) {
      if (h.phase === 'approach' && !wasApproach) approachRuns.push(1);
      wasApproach = h.phase === 'approach';
    }
    expect(approachRuns.length).toBeGreaterThanOrEqual(2);
  });

  it('reports diverted once max approach attempts are exhausted', () => {
    const { nav, history } = simulateMissedApproach(tightPlan, 3600, { missedApproachAltitudeFt: 3400, maxApproachAttempts: 0 });
    expect(history.some((h) => h.phase === 'missed-approach' || h.phase === 'diverted')).toBe(true);
    expect(nav.getMissedApproachAttempts()).toBeGreaterThanOrEqual(1);
    // With zero retries allowed, a miss goes straight to diverted, never a second 'approach'.
    expect(history[history.length - 1]!.phase).toBe('diverted');
  });

  it('lands normally (no missed approach) when the beam is already within tolerance', () => {
    const nav = new Navigator(tightPlan, 5, { missedApproachToleranceDeg: 1 });
    const state: AircraftState = {
      headingDeg: 90,
      altitudeFt: 1000,
      airspeedKt: 140,
      distanceTraveledNm: 0,
      localizerDeviationDeg: 0.1,
      glideslopeDeviationDeg: 0.1,
    };
    let lastPhase = '';
    for (let i = 0; i < 400; i++) {
      const cmd = nav.update(state, 1);
      state.distanceTraveledNm += 140 / 3600;
      lastPhase = cmd.phase;
    }
    expect(lastPhase).toBe('complete');
    expect(nav.getMissedApproachAttempts()).toBe(0);
  });
});

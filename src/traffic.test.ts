import { describe, expect, it } from 'vitest';
import { TrafficManager } from './traffic.ts';
import type { AircraftState, FlightPlan } from './navigator.ts';

const samplePlan: FlightPlan = {
  waypoints: [
    { id: 'DEP', headingDeg: 90, altitudeFt: 5000, airspeedKt: 140, distanceNm: 20 },
    { id: 'TOD', headingDeg: 90, altitudeFt: 1500, airspeedKt: 110, distanceNm: 20 },
  ],
  approach: { courseDeg: 90, thresholdAltitudeFt: 0 },
};

/** Minimal plant: integrates heading/altitude/airspeed/distance from the navigator's command, same style as navigator.test.ts. */
function simplePlant(_id: string, state: AircraftState, command: { bankDeg: number; verticalSpeedFpm: number; throttle: number; phase: string }): AircraftState {
  const dt = 1;
  const next: AircraftState = { ...state };
  next.headingDeg = (((state.headingDeg + command.bankDeg * 0.15 * dt) % 360) + 360) % 360;
  next.altitudeFt = state.altitudeFt + (command.verticalSpeedFpm / 60) * dt;
  next.airspeedKt = state.airspeedKt + ((command.throttle * 160 - state.airspeedKt) / 8) * dt;
  next.distanceTraveledNm = state.distanceTraveledNm + (next.airspeedKt / 3600) * dt;
  if (command.phase === 'approach') {
    next.localizerDeviationDeg = (state.localizerDeviationDeg ?? 5) * 0.98;
    next.glideslopeDeviationDeg = (state.glideslopeDeviationDeg ?? 3) * 0.98;
  }
  return next;
}

describe('TrafficManager spawning', () => {
  it('does not spawn an aircraft before its departure offset', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 100 });
    for (let i = 0; i < 50; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft()).toHaveLength(0);
    expect(mgr.allAircraft()).toHaveLength(1);
    expect(mgr.allAircraft()[0]!.phase).toBe('pending');
  });

  it('spawns an aircraft once its departure offset elapses', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 10 });
    for (let i = 0; i < 20; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft()).toHaveLength(1);
    expect(mgr.activeAircraft()[0]!.id).toBe('AC1');
  });

  it('rejects spawning a duplicate aircraft id', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    expect(() => mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 10 })).toThrow(RangeError);
  });

  it('staggers multiple aircraft departures correctly', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 60 });
    mgr.spawn({ id: 'AC3', plan: samplePlan, departureOffsetSec: 120 });

    for (let i = 0; i < 30; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft().map((a) => a.id)).toEqual(['AC1']);

    for (let i = 0; i < 40; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft().map((a) => a.id).sort()).toEqual(['AC1', 'AC2']);

    for (let i = 0; i < 60; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft().map((a) => a.id).sort()).toEqual(['AC1', 'AC2', 'AC3']);
  });

  it('removes an aircraft from activeAircraft once its flight completes', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    for (let i = 0; i < 6000; i++) mgr.update(1, simplePlant);
    expect(mgr.activeAircraft()).toHaveLength(0);
    expect(mgr.allAircraft()[0]!.phase).toBe('complete');
  });
});

describe('TrafficManager separation', () => {
  it('reports no violation when staggered departures keep same-route aircraft apart', () => {
    const mgr = new TrafficManager({ minSeparationNm: 3 });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 300 });
    for (let i = 0; i < 350; i++) mgr.update(1, simplePlant);
    expect(mgr.checkSeparation()).toEqual([]);
  });

  it('flags a violation when two aircraft on the same route depart too close together', () => {
    const mgr = new TrafficManager({ minSeparationNm: 3 });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 1 });
    for (let i = 0; i < 5; i++) mgr.update(1, simplePlant);
    const violations = mgr.checkSeparation();
    expect(violations.length).toBeGreaterThan(0);
    expect(violations[0]).toMatchObject({ aId: 'AC1', bId: 'AC2' });
  });

  it('does not compare aircraft on different flight plans', () => {
    const mgr = new TrafficManager({ minSeparationNm: 3 });
    const otherPlan: FlightPlan = { ...samplePlan, waypoints: [...samplePlan.waypoints] };
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: otherPlan, departureOffsetSec: 0 });
    for (let i = 0; i < 5; i++) mgr.update(1, simplePlant);
    expect(mgr.checkSeparation()).toEqual([]);
  });
});

describe('TrafficManager real lateral/vertical separation (geomath)', () => {
  it('flags two aircraft on DIFFERENT routes that are actually close in real lat/lon and altitude', () => {
    // checkSeparation() above can never catch this (different FlightPlan
    // objects) -- this is exactly the gap the AUDIT.md flagged as needing
    // real position data from geomath.
    const mgr = new TrafficManager({ minLateralSeparationNm: 5, minVerticalSeparationFt: 1000 });
    const otherPlan: FlightPlan = { ...samplePlan, waypoints: [...samplePlan.waypoints] };
    mgr.spawn({
      id: 'AC1',
      plan: samplePlan,
      departureOffsetSec: 0,
      initialState: { altitudeFt: 5000, latDeg: 38.9, lonDeg: -78.2 },
    });
    mgr.spawn({
      id: 'AC2',
      plan: otherPlan,
      departureOffsetSec: 0,
      // ~1nm away (0.0144 deg lat), 200ft different altitude.
      initialState: { altitudeFt: 5200, latDeg: 38.9144, lonDeg: -78.2 },
    });
    mgr.update(1, simplePlant);
    const violations = mgr.checkLateralSeparation();
    expect(violations).toHaveLength(1);
    expect(violations[0]).toMatchObject({ aId: 'AC1', bId: 'AC2' });
    expect(violations[0]!.lateralSeparationNm).toBeGreaterThan(0.8);
    expect(violations[0]!.lateralSeparationNm).toBeLessThan(1.0);
    expect(violations[0]!.verticalSeparationFt).toBeGreaterThan(50);
    expect(violations[0]!.verticalSeparationFt).toBeLessThan(1000);
  });

  it('does not flag aircraft that are laterally close but vertically well separated', () => {
    const mgr = new TrafficManager({ minLateralSeparationNm: 5, minVerticalSeparationFt: 1000 });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0, initialState: { altitudeFt: 5000, latDeg: 38.9, lonDeg: -78.2 } });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 0, initialState: { altitudeFt: 9000, latDeg: 38.9, lonDeg: -78.2 } });
    mgr.update(1, simplePlant);
    expect(mgr.checkLateralSeparation()).toEqual([]);
  });

  it('does not flag aircraft that are vertically close but laterally well separated', () => {
    const mgr = new TrafficManager({ minLateralSeparationNm: 5, minVerticalSeparationFt: 1000 });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0, initialState: { altitudeFt: 5000, latDeg: 38.9, lonDeg: -78.2 } });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 0, initialState: { altitudeFt: 5050, latDeg: 39.5, lonDeg: -78.2 } });
    mgr.update(1, simplePlant);
    expect(mgr.checkLateralSeparation()).toEqual([]);
  });

  it('skips aircraft with no real position set (most existing tests/consumers)', () => {
    const mgr = new TrafficManager();
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 0 });
    mgr.update(1, simplePlant);
    expect(mgr.checkLateralSeparation()).toEqual([]);
  });

  it('autoResolveConflicts also sends one of a laterally-conflicting pair into a hold', () => {
    const mgr = new TrafficManager({ minLateralSeparationNm: 5, minVerticalSeparationFt: 1000, autoResolveConflicts: true });
    const otherPlan: FlightPlan = { ...samplePlan, waypoints: [...samplePlan.waypoints] };
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0, initialState: { altitudeFt: 5000, latDeg: 38.9, lonDeg: -78.2 } });
    mgr.spawn({ id: 'AC2', plan: otherPlan, departureOffsetSec: 0, initialState: { altitudeFt: 5100, latDeg: 38.9, lonDeg: -78.2 } });
    let sawHold = false;
    for (let i = 0; i < 5; i++) {
      mgr.update(1, simplePlant);
      if (mgr.allAircraft().some((a) => a.phase === 'hold')) sawHold = true;
    }
    expect(sawHold).toBe(true);
    // Deterministic rule: equal altitude-ish here differs (5000 vs ~5100), so the lower one holds.
    const ac1 = mgr.allAircraft().find((a) => a.id === 'AC1')!;
    expect(ac1.phase).toBe('hold');
  });
});

describe('TrafficManager elapsed time', () => {
  it('tracks elapsed simulation seconds', () => {
    const mgr = new TrafficManager();
    mgr.update(10, simplePlant);
    mgr.update(5, simplePlant);
    expect(mgr.getElapsedSec()).toBe(15);
  });
});

describe('TrafficManager conflict resolution', () => {
  it('does not act on violations when autoResolveConflicts is off (default)', () => {
    const mgr = new TrafficManager({ minSeparationNm: 3 });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 1 });
    for (let i = 0; i < 10; i++) mgr.update(1, simplePlant);
    expect(mgr.checkSeparation().length).toBeGreaterThan(0);
    expect(mgr.allAircraft().some((a) => a.phase === 'hold')).toBe(false);
  });

  it('sends the trailing aircraft into a hold when autoResolveConflicts is on', () => {
    const mgr = new TrafficManager({ minSeparationNm: 3, autoResolveConflicts: true });
    mgr.spawn({ id: 'AC1', plan: samplePlan, departureOffsetSec: 0 });
    mgr.spawn({ id: 'AC2', plan: samplePlan, departureOffsetSec: 1 });
    let sawHold = false;
    for (let i = 0; i < 20; i++) {
      mgr.update(1, simplePlant);
      if (mgr.allAircraft().some((a) => a.phase === 'hold')) sawHold = true;
    }
    expect(sawHold).toBe(true);
    // Exactly the trailing aircraft (less distance traveled) gets held, not the lead.
    const ac1 = mgr.allAircraft().find((a) => a.id === 'AC1')!;
    const ac2 = mgr.allAircraft().find((a) => a.id === 'AC2')!;
    const trailing = ac1.state.distanceTraveledNm <= ac2.state.distanceTraveledNm ? ac1 : ac2;
    expect(trailing.phase).toBe('hold');
  });
});

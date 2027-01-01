/**
 * AI traffic manager: spawns and staggers multiple AI aircraft, each
 * flying its own `Navigator`-sequenced flight plan, with basic separation
 * (a minimum-distance check between in-flight aircraft) so traffic doesn't
 * all depart/arrive on top of each other.
 *
 * Radio calls are explicitly out of scope for the return type here --
 * `radio-chatter` is the consumer that should trigger ATC/pilot calls off
 * of the phase transitions this module already reports (see
 * `AircraftInstance.phase` changes in the traffic snapshot).
 */

import { getSphericalAngularDistance } from '@avioweave/geomath';

import { Navigator, type AircraftState, type FlightPlan, type FlightPhase } from './navigator.ts';

/** Mean Earth radius in nautical miles, for converting geomath's radian angular distances to nm. */
const EARTH_RADIUS_NM = 3440.065;
const DEGREES_TO_RADIANS = Math.PI / 180;

export interface TrafficAircraftSpec {
  id: string;
  plan: FlightPlan;
  /** Seconds after the manager's `t=0` that this aircraft should spawn/depart. */
  departureOffsetSec: number;
  /** Initial state at spawn (before departureOffsetSec has elapsed, not simulated). */
  initialState?: Partial<AircraftState>;
}

export interface AircraftSnapshot {
  id: string;
  phase: FlightPhase | 'pending';
  state: AircraftState;
}

export interface SeparationViolation {
  aId: string;
  bId: string;
  /** Nautical miles between the two aircraft's `distanceTraveledNm` along their own routes. Only a same-route proxy, see note on `checkSeparation`. */
  separationNm: number;
}

export interface LateralSeparationViolation {
  aId: string;
  bId: string;
  /** Real great-circle surface distance between the two aircraft's `latDeg`/`lonDeg`, nautical miles (via `@avioweave/geomath`). */
  lateralSeparationNm: number;
  /** Absolute altitude difference, feet. */
  verticalSeparationFt: number;
}

interface ManagedAircraft {
  id: string;
  navigator: Navigator;
  departureOffsetSec: number;
  spawned: boolean;
  state: AircraftState;
}

export interface TrafficManagerOptions {
  /** Minimum along-route separation (nm) enforced between aircraft sharing the same route/plan identity. */
  minSeparationNm?: number;
  /**
   * When true, a same-route separation violation is actually acted on: the
   * trailing aircraft (the one with less `distanceTraveledNm`) is commanded
   * into a one-lap holding pattern at its current heading/altitude via its
   * own `Navigator.requestHold`, a basic classical conflict-resolution
   * action rather than just a detection report. Default false so existing
   * callers that only want `checkSeparation()`'s raw report (e.g. tests)
   * see unchanged behavior.
   */
  autoResolveConflicts?: boolean;
  /**
   * Minimum real great-circle lateral separation (nm) enforced between ANY
   * two active aircraft (regardless of route identity) that both report
   * `latDeg`/`lonDeg` -- unlike `minSeparationNm`'s same-route proxy, this
   * is genuine position-based separation via `@avioweave/geomath`.
   * Default 5nm (TCAS-proximate-traffic-alert-ish, not a real standard).
   */
  minLateralSeparationNm?: number;
  /**
   * Vertical separation (ft) below which two aircraft within
   * `minLateralSeparationNm` of each other actually count as a 3D conflict
   * (aircraft stacked 5000ft apart directly overhead are not a collision
   * risk even at zero lateral separation). Default 1000ft.
   */
  minVerticalSeparationFt?: number;
}

/**
 * Owns a set of AI aircraft, advances each one's `Navigator` once spawned,
 * and staggers spawns by `departureOffsetSec` so traffic naturally spreads
 * out rather than bunching at t=0. Each aircraft still needs its own
 * physics integration driving `AircraftState` (the same minimal plant
 * style used in control.test.ts/navigator.test.ts) -- this class owns
 * scheduling/sequencing/separation, not flight dynamics.
 */
export class TrafficManager {
  private readonly aircraft: ManagedAircraft[] = [];
  private elapsedSec = 0;
  readonly minSeparationNm: number;
  readonly autoResolveConflicts: boolean;
  readonly minLateralSeparationNm: number;
  readonly minVerticalSeparationFt: number;

  constructor(options: TrafficManagerOptions = {}) {
    this.minSeparationNm = options.minSeparationNm ?? 3;
    this.autoResolveConflicts = options.autoResolveConflicts ?? false;
    this.minLateralSeparationNm = options.minLateralSeparationNm ?? 5;
    this.minVerticalSeparationFt = options.minVerticalSeparationFt ?? 1000;
  }

  /** Register a new aircraft to be spawned at its configured offset. */
  spawn(spec: TrafficAircraftSpec): void {
    if (this.aircraft.some((a) => a.id === spec.id)) {
      throw new RangeError(`TrafficManager: aircraft id "${spec.id}" already spawned`);
    }
    this.aircraft.push({
      id: spec.id,
      navigator: new Navigator(spec.plan),
      departureOffsetSec: spec.departureOffsetSec,
      spawned: false,
      state: {
        headingDeg: spec.plan.waypoints[0]?.headingDeg ?? 0,
        altitudeFt: 0,
        airspeedKt: 0,
        distanceTraveledNm: 0,
        ...spec.initialState,
      },
    });
  }

  /** Aircraft currently in flight (spawned and not yet complete). */
  activeAircraft(): AircraftSnapshot[] {
    return this.aircraft
      .filter((a) => a.spawned && a.navigator.getPhase() !== 'complete')
      .map((a) => ({ id: a.id, phase: a.navigator.getPhase(), state: a.state }));
  }

  /** Every registered aircraft's current snapshot, spawned or not. */
  allAircraft(): AircraftSnapshot[] {
    return this.aircraft.map((a) => ({
      id: a.id,
      phase: a.spawned ? a.navigator.getPhase() : 'pending',
      state: a.state,
    }));
  }

  /**
   * Advance the whole traffic simulation by `dt` seconds. `integrate` is
   * called once per spawned, in-progress aircraft with the navigator's
   * command for this tick, and must mutate/return the aircraft's next
   * `AircraftState` -- this keeps TrafficManager plant-agnostic (tests use
   * a simple plant; the real sim will use its own flight physics).
   */
  update(dt: number, integrate: (id: string, state: AircraftState, command: ReturnType<Navigator['update']>) => AircraftState): void {
    this.elapsedSec += dt;
    for (const a of this.aircraft) {
      if (!a.spawned) {
        if (this.elapsedSec >= a.departureOffsetSec) a.spawned = true;
        else continue;
      }
      if (a.navigator.getPhase() === 'complete' || a.navigator.getPhase() === 'diverted') continue;
      const command = a.navigator.update(a.state, dt);
      a.state = integrate(a.id, a.state, command);
    }
    if (this.autoResolveConflicts) this.resolveConflicts();
  }

  /**
   * Act on `checkSeparation()`'s report: for each violating pair, send the
   * trailing aircraft (less `distanceTraveledNm`) into a one-lap hold at
   * its current heading/altitude unless it's already holding. This is a
   * deliberately simple, debuggable conflict-resolution rule -- real
   * lateral/vertical separation and vectoring is future work once the sim
   * provides actual 3D positions (see AUDIT.md), but it proves the traffic
   * manager can genuinely *act* on a detected conflict, not just report it.
   */
  private resolveConflicts(): void {
    for (const violation of this.checkSeparation()) {
      const a = this.aircraft.find((x) => x.id === violation.aId);
      const b = this.aircraft.find((x) => x.id === violation.bId);
      if (!a || !b) continue;
      const trailing = a.state.distanceTraveledNm <= b.state.distanceTraveledNm ? a : b;
      if (trailing.navigator.getPhase() === 'hold') continue;
      trailing.navigator.requestHold({ inboundCourseDeg: trailing.state.headingDeg }, trailing.state);
    }
    for (const violation of this.checkLateralSeparation()) {
      const a = this.aircraft.find((x) => x.id === violation.aId);
      const b = this.aircraft.find((x) => x.id === violation.bId);
      if (!a || !b) continue;
      // Unlike the same-route case, there's no "trailing" aircraft when two
      // routes cross -- pick deterministically (lower altitude holds, so
      // the one already higher keeps its climb/descent profile undisturbed;
      // ties broken by id so the choice is reproducible for tests).
      const holder =
        a.state.altitudeFt !== b.state.altitudeFt
          ? (a.state.altitudeFt < b.state.altitudeFt ? a : b)
          : (a.id <= b.id ? a : b);
      if (holder.navigator.getPhase() === 'hold') continue;
      holder.navigator.requestHold({ inboundCourseDeg: holder.state.headingDeg }, holder.state);
    }
  }

  /**
   * Basic separation check: flags any pair of currently-active aircraft
   * flying the *same flight plan identity* (same route) whose along-route
   * distance-traveled is closer than `minSeparationNm`. This is a
   * deliberately simple proxy for real lateral/vertical separation (which
   * needs real 3D positions from the sim) -- good enough to prove
   * staggered departures actually keep traffic apart on a shared route,
   * not a full conflict-detection system.
   */
  checkSeparation(): SeparationViolation[] {
    const active = this.aircraft.filter((a) => a.spawned && a.navigator.getPhase() !== 'complete');
    const violations: SeparationViolation[] = [];
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        const a = active[i]!;
        const b = active[j]!;
        if (a.navigator.plan !== b.navigator.plan) continue; // only same-route pairs are comparable this way
        const sep = Math.abs(a.state.distanceTraveledNm - b.state.distanceTraveledNm);
        if (sep < this.minSeparationNm) {
          violations.push({ aId: a.id, bId: b.id, separationNm: sep });
        }
      }
    }
    return violations;
  }

  getElapsedSec(): number {
    return this.elapsedSec;
  }

  /**
   * Real 3D-proximity conflict check: flags any pair of currently-active
   * aircraft (regardless of route/plan identity) whose REAL positions
   * (`latDeg`/`lonDeg`) are within `minLateralSeparationNm` great-circle
   * distance AND within `minVerticalSeparationFt` altitude of each other.
   *
   * This is the real lateral/vertical collision-avoidance check the
   * along-route `checkSeparation()` proxy above explicitly could not do
   * (it only ever compared aircraft sharing the exact same `FlightPlan`
   * object). It uses `@avioweave/geomath`'s `getSphericalAngularDistance`
   * for the actual great-circle surface distance between two lat/lon
   * points, converted from radians to nautical miles via the mean Earth
   * radius -- the same primitive geomath's own README flagged as having
   * "no current AvioWeave repo consumer" for this exact use case.
   *
   * Aircraft with no `latDeg`/`lonDeg` set (the majority of this repo's
   * own existing tests, which only model 1D `distanceTraveledNm`) are
   * silently skipped -- this is an additive check, not a replacement for
   * `checkSeparation()`.
   */
  checkLateralSeparation(): LateralSeparationViolation[] {
    const active = this.aircraft.filter(
      (a) => a.spawned && a.navigator.getPhase() !== 'complete' && a.state.latDeg !== undefined && a.state.lonDeg !== undefined,
    );
    const violations: LateralSeparationViolation[] = [];
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        const a = active[i]!;
        const b = active[j]!;
        const angularDistanceRad = getSphericalAngularDistance(
          { latitudeRadians: a.state.latDeg! * DEGREES_TO_RADIANS, longitudeRadians: a.state.lonDeg! * DEGREES_TO_RADIANS },
          { latitudeRadians: b.state.latDeg! * DEGREES_TO_RADIANS, longitudeRadians: b.state.lonDeg! * DEGREES_TO_RADIANS },
        );
        const lateralSeparationNm = angularDistanceRad * EARTH_RADIUS_NM;
        const verticalSeparationFt = Math.abs(a.state.altitudeFt - b.state.altitudeFt);
        if (lateralSeparationNm < this.minLateralSeparationNm && verticalSeparationFt < this.minVerticalSeparationFt) {
          violations.push({ aId: a.id, bId: b.id, lateralSeparationNm, verticalSeparationFt });
        }
      }
    }
    return violations;
  }
}

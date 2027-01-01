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

import { Navigator, type AircraftState, type FlightPlan, type FlightPhase } from './navigator.ts';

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

  constructor(options: TrafficManagerOptions = {}) {
    this.minSeparationNm = options.minSeparationNm ?? 3;
    this.autoResolveConflicts = options.autoResolveConflicts ?? false;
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
}

/**
 * Flight-plan navigator: sequences the hold modes in src/control.ts into a
 * basic phase-of-flight state machine (climb -> cruise -> descend ->
 * approach) for one aircraft following a route.
 *
 * This intentionally stays a thin sequencer: it decides *which* hold mode
 * is active and what its current targets are, and leans on control.ts for
 * all the actual PID math. Route geometry (great-circle legs, waypoints)
 * is expected to come from `geomath`/`pathfinding` once those exist; here
 * a flight plan is just an ordered list of waypoints with a target
 * altitude/speed, which is enough to prove the phase sequencing itself.
 */

import { AirspeedHold, AltitudeHold, GlideslopeHold, HeadingHold, wrapHeadingErrorDeg } from './control.ts';

export type FlightPhase = 'climb' | 'cruise' | 'descend' | 'approach' | 'complete';

export interface Waypoint {
  id: string;
  /** Bearing from the previous point to this one, degrees true. */
  headingDeg: number;
  /** Target altitude at/after this waypoint, feet. */
  altitudeFt: number;
  /** Target airspeed at/after this waypoint, knots. */
  airspeedKt: number;
  /** Distance from the previous waypoint, nautical miles (used to decide "arrived"). */
  distanceNm: number;
}

export interface ApproachSpec {
  /** Final approach course, degrees true. */
  courseDeg: number;
  /** Glidepath altitude at the point `localizerDeviationDeg`/`glideslopeDeviationDeg` are measured relative to. */
  thresholdAltitudeFt: number;
}

export interface FlightPlan {
  waypoints: Waypoint[];
  approach: ApproachSpec;
}

/** Aircraft state the navigator reads and the control laws act on. */
export interface AircraftState {
  headingDeg: number;
  altitudeFt: number;
  airspeedKt: number;
  distanceTraveledNm: number;
  /** Only meaningful once in the 'approach' phase. */
  localizerDeviationDeg?: number;
  glideslopeDeviationDeg?: number;
}

export interface NavigatorCommand {
  phase: FlightPhase;
  bankDeg: number;
  verticalSpeedFpm: number;
  throttle: number;
  /** The waypoint index currently being flown toward, or -1 once on the approach/complete. */
  activeWaypointIndex: number;
}

/**
 * Sequences a `FlightPlan` for one aircraft: climbs out on waypoint 0,
 * flies the cruise legs, descends toward the last waypoint, then hands off
 * to `GlideslopeHold` for the approach. Phase transitions are driven by
 * simple, debuggable thresholds (arrived at waypoint, altitude close to
 * target) rather than anything learned.
 */
export class Navigator {
  readonly plan: FlightPlan;
  private phase: FlightPhase = 'climb';
  private waypointIndex = 0;
  private readonly headingHold = new HeadingHold();
  private readonly altitudeHold = new AltitudeHold();
  private readonly airspeedHold = new AirspeedHold();
  private readonly glideslopeHold = new GlideslopeHold();
  private readonly totalRouteDistanceNm: number;
  /** Extra distance flown on the final approach course before declaring the flight complete. */
  readonly finalApproachDistanceNm: number;

  constructor(plan: FlightPlan, finalApproachDistanceNm = 5) {
    if (plan.waypoints.length === 0) {
      throw new RangeError('FlightPlan must have at least one waypoint');
    }
    this.plan = plan;
    this.finalApproachDistanceNm = finalApproachDistanceNm;
    this.totalRouteDistanceNm = plan.waypoints.reduce((sum, wp) => sum + wp.distanceNm, 0);
  }

  getPhase(): FlightPhase {
    return this.phase;
  }

  getActiveWaypointIndex(): number {
    return this.waypointIndex;
  }

  /** Advance the navigator one tick, returning the control-law commands for this instant. */
  update(state: AircraftState, dt: number): NavigatorCommand {
    this.advancePhaseIfNeeded(state);

    if (this.phase === 'approach') {
      if (state.distanceTraveledNm >= this.totalRouteDistanceNm + this.finalApproachDistanceNm) {
        this.phase = 'complete';
      } else {
        const cmd = this.glideslopeHold.update(
          {
            localizerDeviationDeg: state.localizerDeviationDeg ?? 0,
            glideslopeDeviationDeg: state.glideslopeDeviationDeg ?? 0,
          },
          dt,
        );
        const throttle = this.airspeedHold.update(this.currentWaypoint().airspeedKt, state.airspeedKt, dt);
        return {
          phase: this.phase,
          bankDeg: cmd.bankDeg,
          verticalSpeedFpm: cmd.verticalSpeedFpm,
          throttle,
          activeWaypointIndex: -1,
        };
      }
    }

    if (this.phase === 'complete') {
      return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
    }

    const waypoint = this.currentWaypoint();
    const bankDeg = this.headingHold.update(waypoint.headingDeg, state.headingDeg, dt);
    const verticalSpeedFpm = this.altitudeHold.update(waypoint.altitudeFt, state.altitudeFt, dt);
    const throttle = this.airspeedHold.update(waypoint.airspeedKt, state.airspeedKt, dt);

    return { phase: this.phase, bankDeg, verticalSpeedFpm, throttle, activeWaypointIndex: this.waypointIndex };
  }

  private currentWaypoint(): Waypoint {
    const wp = this.plan.waypoints[Math.min(this.waypointIndex, this.plan.waypoints.length - 1)];
    if (!wp) throw new RangeError('Navigator: no waypoint available');
    return wp;
  }

  private cumulativeDistanceAt(index: number): number {
    let total = 0;
    for (let i = 0; i <= index; i++) total += this.plan.waypoints[i]!.distanceNm;
    return total;
  }

  private advancePhaseIfNeeded(state: AircraftState): void {
    if (this.phase === 'complete' || this.phase === 'approach') return;

    const arrivedAtWaypoint = state.distanceTraveledNm >= this.cumulativeDistanceAt(this.waypointIndex);
    const isLastWaypoint = this.waypointIndex === this.plan.waypoints.length - 1;

    if (arrivedAtWaypoint && isLastWaypoint) {
      // Last waypoint reached -> begin the approach, handing lateral/
      // vertical authority to GlideslopeHold.
      this.phase = 'approach';
      return;
    }

    if (arrivedAtWaypoint) {
      this.waypointIndex += 1;
    }

    // Phase is classified from the *planned* altitude profile (this
    // waypoint's target vs. the previous one's), not from the momentary
    // actual-vs-target altitude comparison -- that keeps the phase label
    // stable for the whole leg instead of flickering between e.g. 'climb'
    // and 'cruise' as the aircraft converges on an unchanged target.
    this.phase = this.classifyPhaseForWaypoint(this.waypointIndex);
  }

  private classifyPhaseForWaypoint(index: number): FlightPhase {
    if (index === 0) return 'climb';
    const tolerance = 50; // feet
    const prevAlt = this.plan.waypoints[index - 1]!.altitudeFt;
    const currAlt = this.plan.waypoints[index]!.altitudeFt;
    if (currAlt > prevAlt + tolerance) return 'climb';
    if (currAlt < prevAlt - tolerance) return 'descend';
    return 'cruise';
  }
}

export { wrapHeadingErrorDeg };

/**
 * Flight-plan navigator: sequences the hold modes in src/control.ts into a
 * basic phase-of-flight state machine (climb -> cruise -> descend ->
 * approach) for one aircraft following a route, plus two real-world edge
 * cases on top of that happy path:
 *
 *  - ATC-directed holding patterns (`requestHold`) at any en-route phase.
 *  - Missed approaches: if the aircraft reaches the runway threshold
 *    without the beam deviations inside tolerance, it flies the missed
 *    approach course back up to a safe altitude, holds over the missed-
 *    approach fix, and re-attempts the approach -- up to `maxApproachAttempts`
 *    retries, after which it gives up and reports `diverted`.
 *
 * This intentionally stays a thin sequencer: it decides *which* hold mode
 * is active and what its current targets are, and leans on control.ts for
 * all the actual PID/holding-pattern math. Route geometry (great-circle
 * legs, waypoints) is expected to come from `geomath`/`pathfinding` once
 * those exist; here a flight plan is just an ordered list of waypoints
 * with a target altitude/speed, which is enough to prove the phase
 * sequencing itself.
 */

import {
  AirspeedHold,
  AltitudeHold,
  GlideslopeHold,
  HeadingHold,
  HoldingPatternHold,
  wrapHeadingErrorDeg,
  type HoldingPatternOptions,
} from './control.ts';

export type FlightPhase =
  | 'climb'
  | 'cruise'
  | 'descend'
  | 'approach'
  | 'hold'
  | 'missed-approach'
  | 'complete'
  | 'diverted';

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
  /**
   * Real ground-track position, decimal degrees (WGS84-ish, no datum
   * correction attempted here). Optional -- most of this repo's own tests
   * never set it and keep using `distanceTraveledNm` as a same-route-only
   * proxy. When both aircraft in a pair have these set, `TrafficManager`
   * can check real lateral separation via `@avioweave/geomath`'s
   * great-circle distance instead of the along-route proxy, which works
   * across *different* routes too (the along-route proxy never could).
   */
  latDeg?: number;
  lonDeg?: number;
}

export interface NavigatorCommand {
  phase: FlightPhase;
  bankDeg: number;
  verticalSpeedFpm: number;
  throttle: number;
  /** The waypoint index currently being flown toward, or -1 once on the approach/hold/missed-approach/complete/diverted. */
  activeWaypointIndex: number;
}

export interface NavigatorOptions {
  /**
   * Altitude to climb to and hold at after a missed approach, feet.
   * Defaults to the approach threshold altitude + 2000ft, a generic stand-
   * in for a real published missed-approach altitude.
   */
  missedApproachAltitudeFt?: number;
  /** Airspeed to hold during the missed-approach climb/hold, knots. Defaults to the last waypoint's airspeed. */
  missedApproachAirspeedKt?: number;
  /**
   * How many missed-approach retries are allowed before the navigator
   * gives up and reports `diverted`. Default 1 (i.e. up to 2 total
   * approach attempts).
   */
  maxApproachAttempts?: number;
  /**
   * Deviation (degrees, both localizer and glideslope) inside which a
   * reached threshold counts as a successful landing rather than a missed
   * approach. Deliberately looser than `GlideslopeHold.captureToleranceDeg`
   * (which means "established on the beam", not "safely on the ground") --
   * default 1.0 degree.
   */
  missedApproachToleranceDeg?: number;
}

/** Options accepted by `Navigator.requestHold`. */
export interface RequestHoldOptions extends Omit<HoldingPatternOptions, 'inboundCourseDeg'> {
  inboundCourseDeg: number;
  /** Altitude to hold at; defaults to the aircraft's altitude when the hold is requested. */
  holdAltitudeFt?: number;
  /** Airspeed to hold at; defaults to the current waypoint's (or missed-approach) target airspeed. */
  holdAirspeedKt?: number;
  /** How many full racetrack laps to fly before resuming. Default 1. */
  laps?: number;
  /** Phase to resume into once the hold completes. Defaults to whatever phase was active when the hold was requested. */
  resumePhase?: FlightPhase;
}

/**
 * Sequences a `FlightPlan` for one aircraft: climbs out on waypoint 0,
 * flies the cruise legs, descends toward the last waypoint, then hands off
 * to `GlideslopeHold` for the approach -- with ATC-style holds and missed
 * approaches layered on top. Phase transitions are driven by simple,
 * debuggable thresholds (arrived at waypoint, altitude close to target,
 * deviation in/out of tolerance) rather than anything learned.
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
  /** Extra distance flown on the final approach course before declaring the flight complete (or checking for a missed approach). */
  readonly finalApproachDistanceNm: number;
  /** Distance threshold at which the *current* approach attempt is evaluated; grows by `finalApproachDistanceNm` on each missed-approach retry. */
  private approachDistanceThresholdNm: number;

  readonly missedApproachAltitudeFt: number;
  readonly missedApproachAirspeedKt: number;
  readonly maxApproachAttempts: number;
  readonly missedApproachToleranceDeg: number;
  private missedApproachAttempts = 0;

  private holdingPattern: HoldingPatternHold | null = null;
  private holdAltitudeFt = 0;
  private holdAirspeedKt = 0;
  private holdTargetLaps = 1;
  private preHoldPhase: FlightPhase = 'cruise';

  constructor(plan: FlightPlan, finalApproachDistanceNm = 5, options: NavigatorOptions = {}) {
    if (plan.waypoints.length === 0) {
      throw new RangeError('FlightPlan must have at least one waypoint');
    }
    this.plan = plan;
    this.finalApproachDistanceNm = finalApproachDistanceNm;
    this.totalRouteDistanceNm = plan.waypoints.reduce((sum, wp) => sum + wp.distanceNm, 0);
    this.approachDistanceThresholdNm = this.totalRouteDistanceNm + this.finalApproachDistanceNm;

    const lastWaypoint = plan.waypoints[plan.waypoints.length - 1]!;
    this.missedApproachAltitudeFt = options.missedApproachAltitudeFt ?? plan.approach.thresholdAltitudeFt + 2000;
    this.missedApproachAirspeedKt = options.missedApproachAirspeedKt ?? lastWaypoint.airspeedKt;
    this.maxApproachAttempts = options.maxApproachAttempts ?? 1;
    this.missedApproachToleranceDeg = options.missedApproachToleranceDeg ?? 1.0;
  }

  getPhase(): FlightPhase {
    return this.phase;
  }

  getActiveWaypointIndex(): number {
    return this.waypointIndex;
  }

  getMissedApproachAttempts(): number {
    return this.missedApproachAttempts;
  }

  /** Current holding-pattern leg/laps, or null if not currently holding. */
  getHoldStatus(): { leg: ReturnType<HoldingPatternHold['getLeg']>; lapsCompleted: number } | null {
    if (!this.holdingPattern) return null;
    return { leg: this.holdingPattern.getLeg(), lapsCompleted: this.holdingPattern.getLapsCompleted() };
  }

  /**
   * Command an ATC-style hold: turn onto the racetrack at (by default) the
   * aircraft's current altitude/airspeed, fly `laps` full racetracks, then
   * resume whatever phase was active (or `resumePhase` if given). No-op if
   * the flight has already ended (`complete`/`diverted`).
   */
  requestHold(options: RequestHoldOptions, currentState?: Pick<AircraftState, 'altitudeFt'>): void {
    if (this.phase === 'complete' || this.phase === 'diverted') return;
    this.preHoldPhase = options.resumePhase ?? this.phase;
    this.holdAltitudeFt = options.holdAltitudeFt ?? currentState?.altitudeFt ?? this.holdAltitudeFt;
    this.holdAirspeedKt = options.holdAirspeedKt ?? this.missedApproachAirspeedKt;
    this.holdTargetLaps = options.laps ?? 1;
    this.holdingPattern = new HoldingPatternHold({
      inboundCourseDeg: options.inboundCourseDeg,
      turnDirection: options.turnDirection,
      legDurationSec: options.legDurationSec,
      maxBankDeg: options.maxBankDeg,
      turnCompleteToleranceDeg: options.turnCompleteToleranceDeg,
    });
    this.phase = 'hold';
  }

  /** Advance the navigator one tick, returning the control-law commands for this instant. */
  update(state: AircraftState, dt: number): NavigatorCommand {
    if (this.phase === 'hold') {
      // holdAltitudeFt defaults lazily to the aircraft's current altitude
      // the first tick a hold with no explicit altitude becomes active.
      if (this.holdAltitudeFt === 0) this.holdAltitudeFt = state.altitudeFt;
      const holdCmd = this.holdingPattern!.update(state.headingDeg, dt);
      const verticalSpeedFpm = this.altitudeHold.update(this.holdAltitudeFt, state.altitudeFt, dt);
      const throttle = this.airspeedHold.update(this.holdAirspeedKt, state.airspeedKt, dt);
      if (holdCmd.lapsCompleted >= this.holdTargetLaps) {
        if (this.preHoldPhase === 'approach') {
          // Re-flying the approach needs its own fresh final-approach leg,
          // measured from *now* (not from wherever the old threshold sat
          // before the hold delayed things) -- otherwise the distance
          // check would fire again on the very next tick.
          this.glideslopeHold.reset();
          this.approachDistanceThresholdNm = state.distanceTraveledNm + this.finalApproachDistanceNm;
        }
        this.phase = this.preHoldPhase;
        this.holdingPattern = null;
        this.holdAltitudeFt = 0;
      }
      return { phase: this.phase, bankDeg: holdCmd.bankDeg, verticalSpeedFpm, throttle, activeWaypointIndex: -1 };
    }

    if (this.phase === 'missed-approach') {
      const missedCourseDeg = this.plan.approach.courseDeg;
      const bankDeg = this.headingHold.update(missedCourseDeg, state.headingDeg, dt);
      const verticalSpeedFpm = this.altitudeHold.update(this.missedApproachAltitudeFt, state.altitudeFt, dt);
      const throttle = this.airspeedHold.update(this.missedApproachAirspeedKt, state.airspeedKt, dt);
      if (Math.abs(state.altitudeFt - this.missedApproachAltitudeFt) < 50) {
        // Leveled off at the missed-approach altitude -- hold over the
        // missed-approach fix before re-attempting the approach.
        this.requestHold(
          {
            inboundCourseDeg: missedCourseDeg,
            holdAltitudeFt: this.missedApproachAltitudeFt,
            holdAirspeedKt: this.missedApproachAirspeedKt,
            resumePhase: 'approach',
          },
          state,
        );
      }
      return { phase: this.phase, bankDeg, verticalSpeedFpm, throttle, activeWaypointIndex: -1 };
    }

    if (this.phase === 'diverted') {
      return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
    }

    this.advancePhaseIfNeeded(state);

    if (this.phase === 'approach') {
      const cmd = this.glideslopeHold.update(
        {
          localizerDeviationDeg: state.localizerDeviationDeg ?? 0,
          glideslopeDeviationDeg: state.glideslopeDeviationDeg ?? 0,
        },
        dt,
      );
      const throttle = this.airspeedHold.update(this.currentWaypoint().airspeedKt, state.airspeedKt, dt);

      if (state.distanceTraveledNm >= this.approachDistanceThresholdNm) {
        const onBeam =
          Math.abs(state.localizerDeviationDeg ?? 99) < this.missedApproachToleranceDeg &&
          Math.abs(state.glideslopeDeviationDeg ?? 99) < this.missedApproachToleranceDeg;
        if (onBeam) {
          this.phase = 'complete';
        } else {
          this.missedApproachAttempts += 1;
          this.phase = this.missedApproachAttempts > this.maxApproachAttempts ? 'diverted' : 'missed-approach';
        }
        return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
      }

      return { phase: this.phase, bankDeg: cmd.bankDeg, verticalSpeedFpm: cmd.verticalSpeedFpm, throttle, activeWaypointIndex: -1 };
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

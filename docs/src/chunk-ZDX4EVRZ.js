import {
  AirspeedHold,
  AltitudeHold,
  GlideslopeHold,
  HeadingHold,
  HoldingPatternHold
} from "./chunk-JSWHK6FB.js";

// src/navigator.ts
var Navigator = class {
  plan;
  phase = "climb";
  waypointIndex = 0;
  headingHold = new HeadingHold();
  altitudeHold = new AltitudeHold();
  airspeedHold = new AirspeedHold();
  glideslopeHold = new GlideslopeHold();
  totalRouteDistanceNm;
  /** Extra distance flown on the final approach course before declaring the flight complete (or checking for a missed approach). */
  finalApproachDistanceNm;
  /** Distance threshold at which the *current* approach attempt is evaluated; grows by `finalApproachDistanceNm` on each missed-approach retry. */
  approachDistanceThresholdNm;
  missedApproachAltitudeFt;
  missedApproachAirspeedKt;
  maxApproachAttempts;
  missedApproachToleranceDeg;
  missedApproachAttempts = 0;
  holdingPattern = null;
  holdAltitudeFt = 0;
  holdAirspeedKt = 0;
  holdTargetLaps = 1;
  preHoldPhase = "cruise";
  constructor(plan, finalApproachDistanceNm = 5, options = {}) {
    if (plan.waypoints.length === 0) {
      throw new RangeError("FlightPlan must have at least one waypoint");
    }
    this.plan = plan;
    this.finalApproachDistanceNm = finalApproachDistanceNm;
    this.totalRouteDistanceNm = plan.waypoints.reduce((sum, wp) => sum + wp.distanceNm, 0);
    this.approachDistanceThresholdNm = this.totalRouteDistanceNm + this.finalApproachDistanceNm;
    const lastWaypoint = plan.waypoints[plan.waypoints.length - 1];
    this.missedApproachAltitudeFt = options.missedApproachAltitudeFt ?? plan.approach.thresholdAltitudeFt + 2e3;
    this.missedApproachAirspeedKt = options.missedApproachAirspeedKt ?? lastWaypoint.airspeedKt;
    this.maxApproachAttempts = options.maxApproachAttempts ?? 1;
    this.missedApproachToleranceDeg = options.missedApproachToleranceDeg ?? 1;
  }
  getPhase() {
    return this.phase;
  }
  getActiveWaypointIndex() {
    return this.waypointIndex;
  }
  getMissedApproachAttempts() {
    return this.missedApproachAttempts;
  }
  /** Current holding-pattern leg/laps, or null if not currently holding. */
  getHoldStatus() {
    if (!this.holdingPattern) return null;
    return { leg: this.holdingPattern.getLeg(), lapsCompleted: this.holdingPattern.getLapsCompleted() };
  }
  /**
   * Command an ATC-style hold: turn onto the racetrack at (by default) the
   * aircraft's current altitude/airspeed, fly `laps` full racetracks, then
   * resume whatever phase was active (or `resumePhase` if given). No-op if
   * the flight has already ended (`complete`/`diverted`).
   */
  requestHold(options, currentState) {
    if (this.phase === "complete" || this.phase === "diverted") return;
    this.preHoldPhase = options.resumePhase ?? this.phase;
    this.holdAltitudeFt = options.holdAltitudeFt ?? currentState?.altitudeFt ?? this.holdAltitudeFt;
    this.holdAirspeedKt = options.holdAirspeedKt ?? this.missedApproachAirspeedKt;
    this.holdTargetLaps = options.laps ?? 1;
    this.holdingPattern = new HoldingPatternHold({
      inboundCourseDeg: options.inboundCourseDeg,
      turnDirection: options.turnDirection,
      legDurationSec: options.legDurationSec,
      maxBankDeg: options.maxBankDeg,
      turnCompleteToleranceDeg: options.turnCompleteToleranceDeg
    });
    this.phase = "hold";
  }
  /** Advance the navigator one tick, returning the control-law commands for this instant. */
  update(state, dt) {
    if (this.phase === "hold") {
      if (this.holdAltitudeFt === 0) this.holdAltitudeFt = state.altitudeFt;
      const holdCmd = this.holdingPattern.update(state.headingDeg, dt);
      const verticalSpeedFpm2 = this.altitudeHold.update(this.holdAltitudeFt, state.altitudeFt, dt);
      const throttle2 = this.airspeedHold.update(this.holdAirspeedKt, state.airspeedKt, dt);
      if (holdCmd.lapsCompleted >= this.holdTargetLaps) {
        if (this.preHoldPhase === "approach") {
          this.glideslopeHold.reset();
          this.approachDistanceThresholdNm = state.distanceTraveledNm + this.finalApproachDistanceNm;
        }
        this.phase = this.preHoldPhase;
        this.holdingPattern = null;
        this.holdAltitudeFt = 0;
      }
      return { phase: this.phase, bankDeg: holdCmd.bankDeg, verticalSpeedFpm: verticalSpeedFpm2, throttle: throttle2, activeWaypointIndex: -1 };
    }
    if (this.phase === "missed-approach") {
      const missedCourseDeg = this.plan.approach.courseDeg;
      const bankDeg2 = this.headingHold.update(missedCourseDeg, state.headingDeg, dt);
      const verticalSpeedFpm2 = this.altitudeHold.update(this.missedApproachAltitudeFt, state.altitudeFt, dt);
      const throttle2 = this.airspeedHold.update(this.missedApproachAirspeedKt, state.airspeedKt, dt);
      if (Math.abs(state.altitudeFt - this.missedApproachAltitudeFt) < 50) {
        this.requestHold(
          {
            inboundCourseDeg: missedCourseDeg,
            holdAltitudeFt: this.missedApproachAltitudeFt,
            holdAirspeedKt: this.missedApproachAirspeedKt,
            resumePhase: "approach"
          },
          state
        );
      }
      return { phase: this.phase, bankDeg: bankDeg2, verticalSpeedFpm: verticalSpeedFpm2, throttle: throttle2, activeWaypointIndex: -1 };
    }
    if (this.phase === "diverted") {
      return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
    }
    this.advancePhaseIfNeeded(state);
    if (this.phase === "approach") {
      const cmd = this.glideslopeHold.update(
        {
          localizerDeviationDeg: state.localizerDeviationDeg ?? 0,
          glideslopeDeviationDeg: state.glideslopeDeviationDeg ?? 0
        },
        dt
      );
      const throttle2 = this.airspeedHold.update(this.currentWaypoint().airspeedKt, state.airspeedKt, dt);
      if (state.distanceTraveledNm >= this.approachDistanceThresholdNm) {
        const onBeam = Math.abs(state.localizerDeviationDeg ?? 99) < this.missedApproachToleranceDeg && Math.abs(state.glideslopeDeviationDeg ?? 99) < this.missedApproachToleranceDeg;
        if (onBeam) {
          this.phase = "complete";
        } else {
          this.missedApproachAttempts += 1;
          this.phase = this.missedApproachAttempts > this.maxApproachAttempts ? "diverted" : "missed-approach";
        }
        return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
      }
      return { phase: this.phase, bankDeg: cmd.bankDeg, verticalSpeedFpm: cmd.verticalSpeedFpm, throttle: throttle2, activeWaypointIndex: -1 };
    }
    if (this.phase === "complete") {
      return { phase: this.phase, bankDeg: 0, verticalSpeedFpm: 0, throttle: 0, activeWaypointIndex: -1 };
    }
    const waypoint = this.currentWaypoint();
    const bankDeg = this.headingHold.update(waypoint.headingDeg, state.headingDeg, dt);
    const verticalSpeedFpm = this.altitudeHold.update(waypoint.altitudeFt, state.altitudeFt, dt);
    const throttle = this.airspeedHold.update(waypoint.airspeedKt, state.airspeedKt, dt);
    return { phase: this.phase, bankDeg, verticalSpeedFpm, throttle, activeWaypointIndex: this.waypointIndex };
  }
  currentWaypoint() {
    const wp = this.plan.waypoints[Math.min(this.waypointIndex, this.plan.waypoints.length - 1)];
    if (!wp) throw new RangeError("Navigator: no waypoint available");
    return wp;
  }
  cumulativeDistanceAt(index) {
    let total = 0;
    for (let i = 0; i <= index; i++) total += this.plan.waypoints[i].distanceNm;
    return total;
  }
  advancePhaseIfNeeded(state) {
    if (this.phase === "complete" || this.phase === "approach") return;
    const arrivedAtWaypoint = state.distanceTraveledNm >= this.cumulativeDistanceAt(this.waypointIndex);
    const isLastWaypoint = this.waypointIndex === this.plan.waypoints.length - 1;
    if (arrivedAtWaypoint && isLastWaypoint) {
      this.phase = "approach";
      return;
    }
    if (arrivedAtWaypoint) {
      this.waypointIndex += 1;
    }
    this.phase = this.classifyPhaseForWaypoint(this.waypointIndex);
  }
  classifyPhaseForWaypoint(index) {
    if (index === 0) return "climb";
    const tolerance = 50;
    const prevAlt = this.plan.waypoints[index - 1].altitudeFt;
    const currAlt = this.plan.waypoints[index].altitudeFt;
    if (currAlt > prevAlt + tolerance) return "climb";
    if (currAlt < prevAlt - tolerance) return "descend";
    return "cruise";
  }
};

export {
  Navigator
};
//# sourceMappingURL=chunk-ZDX4EVRZ.js.map
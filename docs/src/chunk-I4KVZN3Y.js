import {
  AirspeedHold,
  AltitudeHold,
  GlideslopeHold,
  HeadingHold
} from "./chunk-WAVBLX65.js";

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
  /** Extra distance flown on the final approach course before declaring the flight complete. */
  finalApproachDistanceNm;
  constructor(plan, finalApproachDistanceNm = 5) {
    if (plan.waypoints.length === 0) {
      throw new RangeError("FlightPlan must have at least one waypoint");
    }
    this.plan = plan;
    this.finalApproachDistanceNm = finalApproachDistanceNm;
    this.totalRouteDistanceNm = plan.waypoints.reduce((sum, wp) => sum + wp.distanceNm, 0);
  }
  getPhase() {
    return this.phase;
  }
  getActiveWaypointIndex() {
    return this.waypointIndex;
  }
  /** Advance the navigator one tick, returning the control-law commands for this instant. */
  update(state, dt) {
    this.advancePhaseIfNeeded(state);
    if (this.phase === "approach") {
      if (state.distanceTraveledNm >= this.totalRouteDistanceNm + this.finalApproachDistanceNm) {
        this.phase = "complete";
      } else {
        const cmd = this.glideslopeHold.update(
          {
            localizerDeviationDeg: state.localizerDeviationDeg ?? 0,
            glideslopeDeviationDeg: state.glideslopeDeviationDeg ?? 0
          },
          dt
        );
        const throttle2 = this.airspeedHold.update(this.currentWaypoint().airspeedKt, state.airspeedKt, dt);
        return {
          phase: this.phase,
          bankDeg: cmd.bankDeg,
          verticalSpeedFpm: cmd.verticalSpeedFpm,
          throttle: throttle2,
          activeWaypointIndex: -1
        };
      }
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
//# sourceMappingURL=chunk-I4KVZN3Y.js.map
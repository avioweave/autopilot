import {
  Navigator
} from "./chunk-TPAUWFFD.js";

// src/traffic.ts
var TrafficManager = class {
  aircraft = [];
  elapsedSec = 0;
  minSeparationNm;
  autoResolveConflicts;
  constructor(options = {}) {
    this.minSeparationNm = options.minSeparationNm ?? 3;
    this.autoResolveConflicts = options.autoResolveConflicts ?? false;
  }
  /** Register a new aircraft to be spawned at its configured offset. */
  spawn(spec) {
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
        ...spec.initialState
      }
    });
  }
  /** Aircraft currently in flight (spawned and not yet complete). */
  activeAircraft() {
    return this.aircraft.filter((a) => a.spawned && a.navigator.getPhase() !== "complete").map((a) => ({ id: a.id, phase: a.navigator.getPhase(), state: a.state }));
  }
  /** Every registered aircraft's current snapshot, spawned or not. */
  allAircraft() {
    return this.aircraft.map((a) => ({
      id: a.id,
      phase: a.spawned ? a.navigator.getPhase() : "pending",
      state: a.state
    }));
  }
  /**
   * Advance the whole traffic simulation by `dt` seconds. `integrate` is
   * called once per spawned, in-progress aircraft with the navigator's
   * command for this tick, and must mutate/return the aircraft's next
   * `AircraftState` -- this keeps TrafficManager plant-agnostic (tests use
   * a simple plant; the real sim will use its own flight physics).
   */
  update(dt, integrate) {
    this.elapsedSec += dt;
    for (const a of this.aircraft) {
      if (!a.spawned) {
        if (this.elapsedSec >= a.departureOffsetSec) a.spawned = true;
        else continue;
      }
      if (a.navigator.getPhase() === "complete" || a.navigator.getPhase() === "diverted") continue;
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
  resolveConflicts() {
    for (const violation of this.checkSeparation()) {
      const a = this.aircraft.find((x) => x.id === violation.aId);
      const b = this.aircraft.find((x) => x.id === violation.bId);
      if (!a || !b) continue;
      const trailing = a.state.distanceTraveledNm <= b.state.distanceTraveledNm ? a : b;
      if (trailing.navigator.getPhase() === "hold") continue;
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
  checkSeparation() {
    const active = this.aircraft.filter((a) => a.spawned && a.navigator.getPhase() !== "complete");
    const violations = [];
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        const a = active[i];
        const b = active[j];
        if (a.navigator.plan !== b.navigator.plan) continue;
        const sep = Math.abs(a.state.distanceTraveledNm - b.state.distanceTraveledNm);
        if (sep < this.minSeparationNm) {
          violations.push({ aId: a.id, bId: b.id, separationNm: sep });
        }
      }
    }
    return violations;
  }
  getElapsedSec() {
    return this.elapsedSec;
  }
};

export {
  TrafficManager
};
//# sourceMappingURL=chunk-WIWMNZCX.js.map
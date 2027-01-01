import {
  Navigator
} from "./chunk-ZDX4EVRZ.js";

// node_modules/@avioweave/geomath/src/radians/full-turn-radians.ts
var FULL_TURN_RADIANS = Math.PI * 2;

// node_modules/@avioweave/geomath/src/grid/get-band-latitudes.ts
var QUARTER_TURN_RADIANS = Math.PI / 2;

// node_modules/@avioweave/geomath/src/vector/create-surface-normal.ts
function createSurfaceNormal(latitudeRadians, longitudeRadians) {
  if (!Number.isFinite(latitudeRadians)) {
    throw new RangeError("latitudeRadians must be finite");
  }
  if (!Number.isFinite(longitudeRadians)) {
    throw new RangeError("longitudeRadians must be finite");
  }
  const cosLatitude = Math.cos(latitudeRadians);
  return {
    x: cosLatitude * Math.cos(longitudeRadians),
    y: Math.sin(latitudeRadians),
    z: cosLatitude * Math.sin(longitudeRadians)
  };
}

// node_modules/@avioweave/geomath/src/vector/assert-finite-vector.ts
function assertFiniteVector(vector, message) {
  if (![vector.x, vector.y, vector.z].every(Number.isFinite)) {
    throw new RangeError(message);
  }
}

// node_modules/@avioweave/geomath/src/vector/scale-vector.ts
function scaleVector({ x, y, z }, scale) {
  return {
    x: x * scale,
    y: y * scale,
    z: z * scale
  };
}

// node_modules/@avioweave/geomath/src/vector/vector-length.ts
function vectorLength({ x, y, z }) {
  return Math.hypot(x, y, z);
}

// node_modules/@avioweave/geomath/src/vector/normalize-vector.ts
function normalizeVector(vector) {
  assertFiniteVector(
    vector,
    "Spherical vector normalization requires finite vector components."
  );
  const length = vectorLength(vector);
  if (length === 0) {
    return { x: 0, y: 0, z: 0 };
  }
  return scaleVector(vector, 1 / length);
}

// node_modules/@avioweave/geomath/src/surface/get-spherical-angular-distance.ts
function getSphericalAngularDistance(left, right) {
  const leftNormal = normalizeAngularDistanceInput(left);
  const rightNormal = normalizeAngularDistanceInput(right);
  if (vectorLength(leftNormal) === 0 || vectorLength(rightNormal) === 0) {
    throw new RangeError(
      "Spherical angular distance requires non-zero vectors."
    );
  }
  const dotProduct = leftNormal.x * rightNormal.x + leftNormal.y * rightNormal.y + leftNormal.z * rightNormal.z;
  return Math.acos(Math.max(-1, Math.min(1, dotProduct)));
}
function normalizeAngularDistanceInput(input) {
  if ("latitudeRadians" in input) {
    return createSurfaceNormal(input.latitudeRadians, input.longitudeRadians);
  }
  assertFiniteVector(
    input,
    "Spherical angular distance requires finite vector components."
  );
  return normalizeVector(input);
}

// src/traffic.ts
var EARTH_RADIUS_NM = 3440.065;
var DEGREES_TO_RADIANS = Math.PI / 180;
var TrafficManager = class {
  aircraft = [];
  elapsedSec = 0;
  minSeparationNm;
  autoResolveConflicts;
  minLateralSeparationNm;
  minVerticalSeparationFt;
  constructor(options = {}) {
    this.minSeparationNm = options.minSeparationNm ?? 3;
    this.autoResolveConflicts = options.autoResolveConflicts ?? false;
    this.minLateralSeparationNm = options.minLateralSeparationNm ?? 5;
    this.minVerticalSeparationFt = options.minVerticalSeparationFt ?? 1e3;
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
    for (const violation of this.checkLateralSeparation()) {
      const a = this.aircraft.find((x) => x.id === violation.aId);
      const b = this.aircraft.find((x) => x.id === violation.bId);
      if (!a || !b) continue;
      const holder = a.state.altitudeFt !== b.state.altitudeFt ? a.state.altitudeFt < b.state.altitudeFt ? a : b : a.id <= b.id ? a : b;
      if (holder.navigator.getPhase() === "hold") continue;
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
  checkLateralSeparation() {
    const active = this.aircraft.filter(
      (a) => a.spawned && a.navigator.getPhase() !== "complete" && a.state.latDeg !== void 0 && a.state.lonDeg !== void 0
    );
    const violations = [];
    for (let i = 0; i < active.length; i++) {
      for (let j = i + 1; j < active.length; j++) {
        const a = active[i];
        const b = active[j];
        const angularDistanceRad = getSphericalAngularDistance(
          { latitudeRadians: a.state.latDeg * DEGREES_TO_RADIANS, longitudeRadians: a.state.lonDeg * DEGREES_TO_RADIANS },
          { latitudeRadians: b.state.latDeg * DEGREES_TO_RADIANS, longitudeRadians: b.state.lonDeg * DEGREES_TO_RADIANS }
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
};

export {
  TrafficManager
};
//# sourceMappingURL=chunk-5B4OW567.js.map
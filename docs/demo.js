// AvioWeave Autopilot demo. Uses the REAL built library (src/control.ts,
// src/navigator.ts, src/traffic.ts, compiled to docs/src/*.js by `npm run
// build` + copied over -- see README "Updating the demo") to fly two AI
// aircraft through climb -> cruise -> descend -> approach, and renders the
// result in three.js. window.demo exposes a small API for headless checks.
import * as THREE from 'three';
import { TrafficManager } from './src/traffic.js';

const NM_SCALE = 8; // meters per nm (compressed so the whole route fits on screen)
const FT_SCALE = 0.02; // meters per foot of altitude (exaggerated for visibility)

// Real-world reference point (Front Royal, VA area) aircraft positions are
// projected from, so the demo feeds genuine lat/lon into
// TrafficManager.checkLateralSeparation() (@avioweave/geomath's
// getSphericalAngularDistance under the hood) instead of a decoy value.
// Flying due east (heading 090) only advances longitude; this is a
// deliberate flat demo simplification (real heading changes, e.g. during a
// hold's turns, are NOT reflected in lat/lon here) -- good enough to prove
// the real geomath-backed separation check fires on real positions.
const BASE_LAT_DEG = 38.9;
const BASE_LON_DEG = -78.2;
const NM_PER_DEG_LAT = 60;
const NM_PER_DEG_LON_AT_BASE = NM_PER_DEG_LAT * Math.cos((BASE_LAT_DEG * Math.PI) / 180);

// ---------------------------------------------------------------------------
// Flight plan: climb out on RW09 heading, cruise, descend, then an ILS
// approach back to the runway threshold. Two aircraft share the route,
// staggered, to exercise TrafficManager's spawn/separation logic.
// ---------------------------------------------------------------------------
const PLAN = {
  waypoints: [
    { id: 'DEP', headingDeg: 90, altitudeFt: 4000, airspeedKt: 130, distanceNm: 8 },
    { id: 'CRZ', headingDeg: 90, altitudeFt: 4000, airspeedKt: 150, distanceNm: 14 },
    { id: 'TOD', headingDeg: 90, altitudeFt: 1200, airspeedKt: 100, distanceNm: 10 },
  ],
  approach: { courseDeg: 90, thresholdAltitudeFt: 0 },
};
const TOTAL_ROUTE_NM = PLAN.waypoints.reduce((s, w) => s + w.distanceNm, 0);

/** Minimal plant integrating the navigator's commands, same style used in the repo's own tests. */
function integrate(_id, state, command) {
  const dt = 1;
  const next = { ...state };
  if (command.phase === 'approach') {
    next.localizerDeviationDeg = (state.localizerDeviationDeg ?? 5) + command.bankDeg * 0.01 * dt;
    next.glideslopeDeviationDeg = (state.glideslopeDeviationDeg ?? 3) + command.verticalSpeedFpm * 0.0003 * dt;
    next.headingDeg = state.headingDeg;
    next.altitudeFt = Math.max(0, state.altitudeFt + (command.verticalSpeedFpm / 60) * dt);
  } else {
    next.headingDeg = (((state.headingDeg + command.bankDeg * 0.15 * dt) % 360) + 360) % 360;
    next.altitudeFt = Math.max(0, state.altitudeFt + (command.verticalSpeedFpm / 60) * dt);
  }
  next.airspeedKt = Math.max(0, state.airspeedKt + ((command.throttle * 170 - state.airspeedKt) / 8) * dt);
  next.distanceTraveledNm = state.distanceTraveledNm + (next.airspeedKt / 3600) * dt;
  // Real lat/lon, projected east from the base reference point -- fed into
  // TrafficManager.checkLateralSeparation()'s real geomath-backed check.
  next.latDeg = BASE_LAT_DEG;
  next.lonDeg = BASE_LON_DEG + next.distanceTraveledNm / NM_PER_DEG_LON_AT_BASE;
  return next;
}

function freshManager() {
  // autoResolveConflicts: true -- this isn't just a visual twin of two
  // planes flying a pattern, it's the real TrafficManager.resolveConflicts()
  // logic. AW2 departs close enough behind AW1 (real separation minimum is
  // minSeparationNm=3) that it WILL trip a same-route conflict partway
  // through the route; watch for it to peel into a holding racetrack
  // (phase 'hold') until separation is restored, then resume its own plan.
  const mgr = new TrafficManager({
    minSeparationNm: 3,
    minLateralSeparationNm: 5,
    minVerticalSeparationFt: 1000,
    autoResolveConflicts: true,
  });
  mgr.spawn({
    id: 'AW1',
    plan: PLAN,
    departureOffsetSec: 0,
    initialState: { localizerDeviationDeg: 6, glideslopeDeviationDeg: 4, latDeg: BASE_LAT_DEG, lonDeg: BASE_LON_DEG },
  });
  mgr.spawn({
    id: 'AW2',
    plan: PLAN,
    departureOffsetSec: 150,
    initialState: { localizerDeviationDeg: -5, glideslopeDeviationDeg: 3.5, latDeg: BASE_LAT_DEG, lonDeg: BASE_LON_DEG },
  });
  return mgr;
}

/**
 * Force the first currently-established aircraft to miss its approach, by
 * kicking its localizer/glideslope deviation far off the beam AND fast-
 * forwarding it right up to the final-approach distance threshold -- the
 * same Navigator code path a real bad intercept or last-second wind gust
 * would trigger, timed so there's no runway left to self-correct before
 * the distance check fires. Demonstrates the missed-approach -> climb ->
 * hold -> retry sequence (src/navigator.ts 'missed-approach'/'hold'
 * phases) live.
 */
function forceGoAround() {
  const approaching = manager.activeAircraft().find((a) => a.phase === 'approach');
  if (!approaching) return;
  approaching.state.localizerDeviationDeg = 20;
  approaching.state.glideslopeDeviationDeg = 20;
  approaching.state.distanceTraveledNm = Math.max(approaching.state.distanceTraveledNm, TOTAL_ROUTE_NM + 5 - 0.05);
}

/**
 * Force a REAL lateral/vertical conflict via actual lat/lon/altitude --
 * the kind checkSeparation()'s along-route-distance proxy can never detect
 * (it only compares aircraft on the exact same FlightPlan object at the
 * same along-route distance). integrate() recomputes lat/lon from
 * distanceTraveledNm every tick, so snapping latDeg/lonDeg directly would
 * get overwritten on the very next tick before resolveConflicts() runs --
 * instead this snaps AW2's distanceTraveledNm (and altitude) to match
 * AW1's, which keeps their real computed positions together across
 * several ticks (both are still moving, but at similar speed) long enough
 * for the next tick's TrafficManager.checkLateralSeparation() (real
 * great-circle distance via @avioweave/geomath's
 * getSphericalAngularDistance) to report a genuine violation and
 * autoResolveConflicts to send one of them into a hold -- demonstrating
 * the actual wired-in geomath consumer, not a scripted twin.
 */
function forceLateralConflict() {
  const aw1 = manager.allAircraft().find((a) => a.id === 'AW1');
  const aw2 = manager.allAircraft().find((a) => a.id === 'AW2');
  if (!aw1 || !aw2 || aw1.phase === 'pending' || aw2.phase === 'pending') return;
  aw2.state.distanceTraveledNm = aw1.state.distanceTraveledNm;
  aw2.state.altitudeFt = aw1.state.altitudeFt + 100;
}

// ---------------------------------------------------------------------------
// three.js scene
// ---------------------------------------------------------------------------
const canvas = document.getElementById('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x010b19);
scene.fog = new THREE.Fog(0x010b19, 400, 1400);

const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 5000);
camera.position.set(-60, 90, 180);

scene.add(new THREE.AmbientLight(0x6688aa, 0.8));
const sun = new THREE.DirectionalLight(0xffffff, 1.1);
sun.position.set(200, 300, 100);
scene.add(sun);

// Ground + simple route marker (east = +x = the flight plan's heading 090).
const ground = new THREE.Mesh(
  new THREE.PlaneGeometry(4000, 4000),
  new THREE.MeshStandardMaterial({ color: 0x0a2038, roughness: 1 }),
);
ground.rotation.x = -Math.PI / 2;
ground.position.y = -1;
scene.add(ground);

const routeLen = TOTAL_ROUTE_NM * NM_SCALE;
const routeLine = new THREE.Line(
  new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(routeLen, 0, 0)]),
  new THREE.LineBasicMaterial({ color: 0x2a4a6a }),
);
scene.add(routeLine);

// Runway at the start (aircraft depart east, then the approach brings them
// back to land heading east too, for a simple closed "pattern" look).
const runway = new THREE.Mesh(
  new THREE.PlaneGeometry(6, 60),
  new THREE.MeshStandardMaterial({ color: 0x3a3d42 }),
);
runway.rotation.x = -Math.PI / 2;
runway.rotation.z = Math.PI / 2;
runway.position.set(-20, -0.95, 0);
scene.add(runway);

function makeAircraftMesh(color) {
  const group = new THREE.Group();
  const bodyMat = new THREE.MeshStandardMaterial({ color });
  const fuselage = new THREE.Mesh(new THREE.ConeGeometry(0.9, 5, 10), bodyMat);
  fuselage.rotation.z = -Math.PI / 2;
  group.add(fuselage);
  const wing = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.15, 7), bodyMat);
  group.add(wing);
  const tail = new THREE.Mesh(new THREE.BoxGeometry(0.15, 1.4, 1.6), bodyMat);
  tail.position.set(-2.1, 0.6, 0);
  group.add(tail);
  return group;
}

const aircraftMeshes = {
  AW1: makeAircraftMesh(0x00f2f2),
  AW2: makeAircraftMesh(0xff8a3d),
};
for (const mesh of Object.values(aircraftMeshes)) scene.add(mesh);

const traceMaterial = new THREE.LineBasicMaterial({ color: 0x00f2f2, transparent: true, opacity: 0.55 });
const traces = { AW1: [], AW2: [] };
const traceLines = {
  AW1: new THREE.Line(new THREE.BufferGeometry(), traceMaterial),
  AW2: new THREE.Line(new THREE.BufferGeometry(), traceMaterial.clone()),
};
traceLines.AW2.material.color.set(0xff8a3d);
for (const line of Object.values(traceLines)) scene.add(line);

function resize() {
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(1, rect.width);
  const h = Math.max(1, rect.height || 480);
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);

// ---------------------------------------------------------------------------
// UI wiring
// ---------------------------------------------------------------------------
const $ = (id) => document.getElementById(id);
const hud = $('hud');
const telemetry = $('telemetry');
const timeScaleEl = $('timeScale');
const timeScaleOut = $('timeScaleOut');
const traceToggle = $('traceToggle');
const followToggle = $('followToggle');
const restartBtn = $('restartBtn');
const goAroundBtn = $('goAroundBtn');
const lateralConflictBtn = $('lateralConflictBtn');

let manager = freshManager();
let lastFrameMs = performance.now();

function positionFor(id, state) {
  const nm = Math.min(state.distanceTraveledNm, TOTAL_ROUTE_NM + manager.minSeparationNm);
  const x = nm * NM_SCALE;
  const y = state.altitudeFt * FT_SCALE;
  // During approach, the localizer deviation gives a small lateral offset.
  const z = state.localizerDeviationDeg !== undefined && manager.activeAircraft().some((a) => a.id === id && a.phase === 'approach')
    ? state.localizerDeviationDeg * 2
    : 0;
  return new THREE.Vector3(x, y, z);
}

function stepSim(simDtSec) {
  manager.update(simDtSec, integrate);
}

function updateVisuals() {
  for (const snap of manager.allAircraft()) {
    const mesh = aircraftMeshes[snap.id];
    if (!mesh) continue;
    if (snap.phase === 'pending') {
      mesh.visible = false;
      continue;
    }
    mesh.visible = snap.phase !== 'complete';
    const pos = positionFor(snap.id, snap.state);
    mesh.position.copy(pos);
    mesh.rotation.y = -(snap.state.headingDeg - 90) * (Math.PI / 180);

    if (traceToggle.checked && snap.phase !== 'pending') {
      const pts = traces[snap.id];
      pts.push(pos.clone());
      if (pts.length > 1200) pts.shift();
      traceLines[snap.id].geometry.setFromPoints(pts);
      traceLines[snap.id].visible = true;
    } else {
      traceLines[snap.id].visible = false;
    }
  }

  if (followToggle.checked) {
    const lead = manager.activeAircraft()[0] ?? manager.allAircraft()[0];
    if (lead) {
      const pos = positionFor(lead.id, lead.state);
      camera.position.lerp(new THREE.Vector3(pos.x - 60, pos.y + 40, pos.z + 90), 0.05);
      camera.lookAt(pos.x + 10, pos.y, pos.z);
    }
  }

  const lines = manager.allAircraft().map((a) => {
    const s = a.state;
    return `${a.id.padEnd(4)} ${a.phase.padEnd(8)} alt ${s.altitudeFt.toFixed(0).padStart(5)}ft  hdg ${s.headingDeg
      .toFixed(0)
      .padStart(3)}  spd ${s.airspeedKt.toFixed(0).padStart(3)}kt  dist ${s.distanceTraveledNm.toFixed(1)}nm`;
  });
  hud.textContent = lines.join('\n');

  // Rebuilt via safe DOM methods (not innerHTML) even though phase/id come
  // only from this module's own fixed aircraft ids and FlightPhase union.
  telemetry.replaceChildren(
    ...manager.allAircraft().flatMap((a) => {
      const dt = document.createElement('dt');
      dt.textContent = `${a.id} phase`;
      const dd = document.createElement('dd');
      dd.textContent = a.phase;
      return [dt, dd];
    }),
  );
}

function animate(nowMs) {
  const wallDtSec = Math.min(0.25, (nowMs - lastFrameMs) / 1000);
  lastFrameMs = nowMs;
  const timeScale = Number(timeScaleEl.value);
  timeScaleOut.textContent = String(timeScale);
  stepSim(wallDtSec * timeScale);
  updateVisuals();
  resize();
  renderer.render(scene, camera);
  requestAnimationFrame(animate);
}

restartBtn.addEventListener('click', () => {
  manager = freshManager();
  traces.AW1.length = 0;
  traces.AW2.length = 0;
});
if (goAroundBtn) goAroundBtn.addEventListener('click', forceGoAround);
if (lateralConflictBtn) lateralConflictBtn.addEventListener('click', forceLateralConflict);

resize();
requestAnimationFrame((t) => {
  lastFrameMs = t;
  requestAnimationFrame(animate);
});

// Headless-check API (used by the repo's own smoke tests / screenshots).
window.demo = {
  getManager: () => manager,
  getAllAircraft: () => manager.allAircraft(),
  stepSimSeconds: (sec) => stepSim(sec),
  forceGoAround,
  forceLateralConflict,
  checkLateralSeparation: () => manager.checkLateralSeparation(),
};

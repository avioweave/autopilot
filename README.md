# AvioWeave Autopilot

AI flight control for **non-player aircraft** in the AvioWeave sim — other planes flying
themselves, not just a player-facing autopilot assist.

## Why this repo exists

Lewis (2026-12-31), listing concrete small-model-worthy tasks: *"how other planes may fly on
their own."* Traffic/AI aircraft that just follow a fixed spline look robotic; real autopilot
behavior (hold heading, intercept a glideslope, react to wind) is classical control theory, and
the org already has real cockpit/instrument-panel work to ground it in.

## Scope — classical control first, learned residual second

1. **Flight control laws** (`src/control.ts`) — standard PID-based hold modes: heading hold,
   altitude hold, airspeed hold, ILS glideslope/localizer intercept, holding patterns. This is
   the bulk of the repo and is *not* a neural net — it's the same math real autopilots use, and
   it needs to be correct and debuggable on its own before any learned layer touches it.
2. **Waypoint/flight-plan following** (`src/navigator.ts`) — sequences holds to fly a route:
   climb-out, cruise leg, descent, approach, using `pathfinding` (once it exists) or
   `geomath`/`trace` for the route geometry over the sim's terrain/airspace.
3. **AI traffic behavior** (`src/traffic.ts`) — spawns and manages multiple AI aircraft with
   staggered departure/arrival, basic separation/avoidance, and radio calls via
   `radio-chatter`.
4. **Learned residual correction** (`src/residual.ts`, optional, built on `minds`) — a small net
   trained on logged path-error data for one narrow regime where hand-tuned PID alone looks
   stiff (e.g. flare timing variance per aircraft weight class, gust-response smoothing). This is
   explicitly a *residual* added on top of the classical control law, never a replacement for it
   — keeps the system debuggable and the net's job narrow, per the project's small-niche-model
   principle.

## Consumers / dependents

- `sim`, `cockpit` — player sees AI traffic flying convincingly in the shared world.
- `radio-chatter` — AI aircraft trigger realistic ATC/pilot calls at the right flight phases.
- `minds` — houses the optional residual-correction net described in (4).

## Non-goals

- Not a flight-dynamics/physics engine (that's whatever the sim's own vehicle physics is) — this
  repo is the *decision* layer (what heading/altitude/throttle to command), not lift/drag math.
- Not a general "AI pilot that can reason about anything" — scoped to following a flight plan and
  flying known hold-mode maneuvers correctly.

## Status

v1 shipped 2026-12-31: `src/control.ts` (PID heading/altitude/airspeed hold + ILS glideslope/
localizer intercept, with anti-windup), `src/navigator.ts` (phase sequencer: climb -> cruise ->
descend -> approach -> complete) and `src/traffic.ts` (spawn/stagger multiple AI aircraft +
basic same-route separation check) are real, tested TypeScript, not a scaffold.

2027-01-01 audit landed two genuine gaps the v1 scope had claimed but not built, plus real
(not just reported) traffic conflict resolution — see `AUDIT.md` for the full writeup:
- `src/control.ts`: `HoldingPatternHold` — a classical racetrack holding pattern.
- `src/navigator.ts`: `requestHold()` (ATC-directed holds at any phase) and a `missed-approach`
  /`hold`/`diverted` sequence when the approach isn't captured by the final-approach threshold
  (with `maxApproachAttempts` retries before giving up).
- `src/traffic.ts`: `TrafficManagerOptions.autoResolveConflicts` — a detected same-route
  separation violation now actually commands the trailing aircraft into a hold, not just a
  report.

2027-01-01 cross-audit: `TrafficManager` now also depends on `@avioweave/geomath` for REAL
lateral/vertical separation (`checkLateralSeparation()`), not just the same-route distance proxy
above. This closes the gap the first 2027-01-01 audit explicitly flagged as blocked on
`geomath`/`pathfinding` providing real position math — see `AUDIT.md` for the details.

`src/residual.ts` is still the documented extension point from (4) above — it throws on use and
is NOT implemented; it's blocked on `avioweave/minds` landing first. See `avioweave/avioweave`
tracker.

## Install / build / test

```sh
npm install
npm test          # vitest — unit tests proving PID/hold convergence, phase sequencing, missed
                  # approaches, ATC holds, traffic conflict resolution and real
                  # geomath-backed lateral/vertical separation (55 tests)
npm run typecheck  # tsc --noEmit
npm run build      # tsup -> dist/ (ESM + CJS + .d.ts), one entry per src/ module
```

## Usage

```ts
import { HeadingHold, AltitudeHold, AirspeedHold, GlideslopeHold } from '@avioweave/autopilot/control';
import { Navigator } from '@avioweave/autopilot/navigator';
import { TrafficManager } from '@avioweave/autopilot/traffic';

const hold = new HeadingHold();
const bankDeg = hold.update(/* targetHeadingDeg */ 90, /* currentHeadingDeg */ 60, /* dt seconds */ 0.1);

const nav = new Navigator({
  waypoints: [
    { id: 'DEP', headingDeg: 90, altitudeFt: 4000, airspeedKt: 130, distanceNm: 8 },
    { id: 'TOD', headingDeg: 90, altitudeFt: 1200, airspeedKt: 100, distanceNm: 10 },
  ],
  approach: { courseDeg: 90, thresholdAltitudeFt: 0 },
});
const command = nav.update(aircraftState, dt); // -> { phase, bankDeg, verticalSpeedFpm, throttle, ... }

const traffic = new TrafficManager({ minSeparationNm: 3 });
traffic.spawn({ id: 'AW1', plan, departureOffsetSec: 0 });
traffic.update(dt, (id, state, cmd) => /* your sim's own flight-dynamics integration */ nextState);
```

`Navigator`/`TrafficManager` are deliberately plant-agnostic: they compute commands from the
PID control laws, but integrating those commands into an actual position/attitude is left to the
caller (the real sim's flight physics, or a simple plant like the ones `src/*.test.ts` and the
`docs/` demo use).

## Live demo

https://avioweave.github.io/autopilot/ — two AI aircraft fly a real climb/cruise/descend/ILS-
approach pattern in three.js, driven every tick by the actual compiled `Navigator`/`TrafficManager`/
hold-mode code (not a scripted animation). The second aircraft departs close enough behind the
first to trip `TrafficManager`'s real separation check (`autoResolveConflicts: true`) and fly a
holding racetrack before resuming; a "Force go-around" button reliably drives the approaching
aircraft through a real missed-approach -> hold -> retry -> land sequence. Each aircraft also
carries a real lat/lon, fed into `TrafficManager.checkLateralSeparation()` (real great-circle
distance via `@avioweave/geomath`'s `getSphericalAngularDistance`); a "Force real lateral
conflict" button snaps the two aircraft onto (nearly) the same real position/altitude to trigger
it live. Source: `docs/index.html` + `docs/demo.js`.

### Updating the demo after a src/ change

The demo imports a built copy of the library (plain ESM, no bundler needed for GitHub Pages).
`@avioweave/geomath` is a raw-TypeScript-only package with no build/dist of its own, so
`tsup.config.ts` sets `noExternal: ['@avioweave/geomath']` to inline it into this package's own
`dist/*.js` — otherwise the browser demo (a plain `<script type="module">`, no bundler, only an
import map for `three`) would fail to resolve the bare `@avioweave/geomath` specifier at runtime
(Node/bundler consumers don't hit this, since they have `node_modules` to fall back to):

```sh
npm run build
npm run build:docs   # copies dist/*.{js,js.map} into docs/src/ (never hand-copy -- it also
                      # removes stale chunk files a previous build left behind)
```

`docs/vendor/three.module.min.js` is vendored three.js (same copy used by sibling repos'
demos, see `docs/vendor/three-LICENSE`).

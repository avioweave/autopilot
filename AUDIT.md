# AUDIT — avioweave/autopilot

Audit performed 2027-01-01 per Lewis's request: find genuine gaps (PID tuning
realism, flight-plan edge cases like holds/missed approaches, AI traffic
variety/collision avoidance, live demo coverage) in the v1 shipped 2026-12-31
(commit `34c6c93`) and fix what matches the repo's existing classical-control-
first pattern.

## Findings and fixes

### 1. Holding patterns — genuinely missing, now built (real gap, fixed)

The README's own scope section (item 1) already claimed "holding patterns"
as part of `src/control.ts`, but no such code existed — `control.ts` only had
heading/altitude/airspeed hold and ILS glideslope intercept. This was a real
gap between documented scope and shipped code.

Added `HoldingPatternHold` (`src/control.ts`): a classical racetrack hold —
turn outbound away from the fix (fixed turn direction, not shortest-path),
fly a timed outbound leg, turn back inbound, fly a timed inbound leg, repeat.
Heading/time based only, consistent with the rest of the repo's plant-
agnostic style (no real position tracking — that's `geomath`/`pathfinding`'s
job once it exists). Known simplification: straight legs don't correct for
wind drift (the repo doesn't model wind anywhere yet).

Wired into `Navigator` via a new public `requestHold()` method: commands an
ATC-style hold at the aircraft's current altitude/heading, flies the
requested number of laps, then resumes whatever phase was active beforehand
(or an explicit `resumePhase`). This covers the generic "ATC tells you to
hold" case, not just the missed-approach case below.

Tests: `src/control.test.ts` `HoldingPatternHold` describe block (turn
direction, bank-angle limits, leg cycling, lap counting, reset).
`src/navigator.test.ts` `Navigator ATC-directed holding` describe block.

### 2. Missed approaches — genuinely missing, now built (real gap, fixed)

Before this audit, `Navigator` always transitioned `approach -> complete`
once the final-approach distance was covered, with **no check that the
aircraft was actually on the beam**. An aircraft that never captured the ILS
(bad intercept, divergence, whatever) would still be marked `complete` —
unrealistic and a real correctness gap for "flight-plan edge cases."

Added a `missed-approach` phase and a `diverted` terminal phase:
- At the final-approach distance threshold, `Navigator` now checks whether
  localizer/glideslope deviation is within `missedApproachToleranceDeg`
  (default 1.0°, looser than `GlideslopeHold.captureToleranceDeg`'s 0.15° —
  "established on the beam" and "safely on the ground" are different bars).
- If not on the beam: climbs on the missed-approach course to
  `missedApproachAltitudeFt` (default: threshold altitude + 2000ft), levels
  off, holds over the missed-approach fix via `requestHold`, then re-attempts
  the approach with a fresh final-approach leg.
- After `maxApproachAttempts` misses (default 1, i.e. one retry / two total
  attempts), the flight reports `diverted` instead of retrying forever.

Tests: `src/navigator.test.ts` `Navigator missed approach` describe block —
forces a miss via a large initial beam deviation + a short final-approach
leg (the correction gain is too weak to converge from 15° in time), proves
the missed-approach -> hold -> retry -> (land or divert) sequence, and proves
a normal landing still completes cleanly with zero missed-approach attempts
when the beam is already within tolerance.

### 3. AI traffic collision avoidance was detection-only — now actually resolves conflicts (real gap, fixed)

`TrafficManager.checkSeparation()` only ever *reported* violations; nothing
in the traffic manager *acted* on a detected conflict. That's a real gap
against "collision avoidance" — a report nobody reads isn't avoidance.

Added `TrafficManagerOptions.autoResolveConflicts` (default `false`, so
existing callers/tests that want the raw report see unchanged behavior).
When enabled, `TrafficManager` now calls each same-route violation's trailing
aircraft (less `distanceTraveledNm`) into a one-lap hold via its own
`Navigator.requestHold()`, then lets it resume once the hold completes — a
deliberately simple, debuggable classical conflict-resolution rule.

Tests: `src/traffic.test.ts` `TrafficManager conflict resolution` describe
block (off by default stays report-only; on actually holds the trailing
aircraft, not the lead).

### 4. PID tuning realism — reviewed, no changes needed

Re-derived each hold mode's gains against the existing convergence/stability
tests (`control.test.ts`): heading hold (kp=1.8, ki=0.08, kd=0.6, max bank
25°), altitude hold (kp=45, ki=1.2, kd=90, max 1000fpm), airspeed hold
(gains scaled to throttle range), ILS localizer/glideslope (kp=12/350 with
derivative damping, 0.15° capture tolerance). All of these already converge
within tight, explicitly tested tolerances without oscillation growth, and
the anti-windup/derivative-on-measurement design in `PidController` is
textbook-correct. Nothing here looked like a genuine realism gap worth
touching — tuning further without real flight-test data to validate against
would just be guessing different numbers, not a real fix.

### 5. Live demo coverage — was v1-only, now exercises every new path

The original demo (`docs/demo.js`) only showed the happy-path climb/cruise/
descend/approach/complete sequence with a large (900s) stagger between the
two aircraft, which meant `TrafficManager`'s own separation logic never
actually triggered. Updated:

- `TrafficManager` is constructed with `autoResolveConflicts: true` and the
  two aircraft now depart only 150s apart (real minimum separation is still
  3nm), so the conflict-resolution hold genuinely fires during a normal run
  — verified live (see Verification below): the trailing aircraft visibly
  flies a holding racetrack before resuming its route.
- Added a "Force go-around" button (`window.demo.forceGoAround()`) that
  kicks the currently-established aircraft's beam deviation off-tolerance
  and advances it to the final-approach threshold, reliably triggering a
  real missed approach -> climb -> hold -> retry -> land sequence through
  the actual compiled `Navigator` code (not a scripted animation).
- Copy/meta tags and the "What this proves" panel updated to describe what's
  now actually demonstrated.

Known demo-model limitation (not a `src/` bug): the demo's `AircraftState`
only tracks 1D `distanceTraveledNm`, not real XYZ position (the repo's own
documented non-goal — that's `geomath`/`pathfinding`'s job). While an
aircraft circles in a hold, `distanceTraveledNm` keeps accumulating from its
airspeed even though it isn't actually progressing toward the next waypoint,
so post-hold phase classification can look slightly "ahead" of where the
aircraft visually is. This is a pre-existing property of the repo's
position-agnostic design (every hold mode and `Navigator`/`TrafficManager`
already documents this tradeoff), not something this audit's changes
introduced or could fix without the real geometry dependency the README
already says is out of scope for now.

## Out of scope, documented honestly (not fixed, and why)

- **Real lateral/vertical 3D collision avoidance** (actual aircraft
  positions, not the same-route along-route-distance proxy
  `checkSeparation()` uses). This needs real position data from
  `geomath`/`pathfinding`, which the README already states doesn't exist
  yet. The conflict-resolution fix above (#3) is the most this repo can
  honestly do without that dependency.
- **Wind modeling** anywhere in the control laws (heading hold, holding
  pattern straight legs, glideslope intercept). No part of this repo
  currently models wind; adding it would be a cross-cutting change touching
  every hold mode's plant-interaction contract, not a narrow fix. Flagging
  it explicitly since "react to wind" is literally named in the README's own
  "why this repo exists" section.
- **`src/residual.ts`** (the learned-residual correction layer): still an
  intentional, documented, throwing stub. Unchanged — it's explicitly
  blocked on `avioweave/minds` landing first, per the existing design (and
  per Lewis's classical-core-first rule: no speculative net before the
  classical baseline + real usage data exists).
- **Radio-chatter hooks on the new phases**: `hold`/`missed-approach`/
  `diverted` are new `FlightPhase` values `radio-chatter` (when it exists)
  should eventually trigger calls on ("AW1, entering the hold", "going
  around"), same as the existing phase transitions. Not implemented here —
  out of this repo's scope per its own README ("Radio calls are explicitly
  out of scope for the return type here").
- **Real approach-reattempt geometry**: when a missed approach resumes into
  `'approach'` after the hold, the navigator gives it a fresh
  `finalApproachDistanceNm`-long final leg measured from wherever
  `distanceTraveledNm` happens to be at that moment, not from an actual
  re-intercept of the localizer from a real position. This is consistent
  with the rest of the repo's distance-proxy model but is a known
  simplification worth replacing once real route geometry exists.

## 2027-01-01 cross-audit addendum: real lateral/vertical collision avoidance (geomath wired in)

The original audit above explicitly named "real lateral/vertical 3D collision avoidance" as out
of scope, blocked on `geomath`/`pathfinding` providing real position data. A parallel cross-repo
audit (geomath/charts/maps/astronomy) found that `avioweave/geomath` already shipped the exact
primitive needed (`getSphericalAngularDistance`, a real great-circle distance between two lat/lon
points) but had **zero consumers anywhere in the org** — its own README says so explicitly
("No current AvioWeave repo has an immediate consumer for this"). Per the org's standing rule for
an unconsumed shared library (wire in a real consumer rather than leaving it as a documented
candidate), this repo now depends on it for real:

- Added `@avioweave/geomath` as a real dependency (`git+https://github.com/avioweave/geomath.git`,
  pinned to commit `8f05310`). Geomath ships raw, unbundled TypeScript with no `dist/` of its own
  (`"main": "src/index.ts"`), so `tsconfig.json`'s existing `moduleResolution: "Bundler"` +
  `allowImportingTsExtensions` already let Node/bundler consumers (and `tsc --noEmit`) resolve it
  directly — but the `docs/` demo serves `dist/*.js` straight to the browser via a plain
  `<script type="module">` with no bundler, which can't resolve a bare `@avioweave/geomath`
  specifier at runtime. Added `tsup.config.ts` with `noExternal: ['@avioweave/geomath']` so it's
  inlined into `dist/*.js` (geomath is tiny and zero-dependency, so this has no real downside) —
  this was caught as a genuine live-demo bug during verification (see below), not assumed away.
- `AircraftState` (`src/navigator.ts`) gained optional `latDeg`/`lonDeg` fields — additive, so
  every existing test/consumer using only `distanceTraveledNm` is unaffected.
- `TrafficManager.checkLateralSeparation()` (`src/traffic.ts`): flags any pair of active aircraft
  (regardless of route/`FlightPlan` identity — the thing `checkSeparation()`'s proxy explicitly
  could never do) whose real lat/lon are within `minLateralSeparationNm` (default 5nm, via
  `getSphericalAngularDistance` converted from radians to nm) AND whose altitudes are within
  `minVerticalSeparationFt` (default 1000ft) — a genuine 3D proximity check, not a 1D along-route
  proxy. `resolveConflicts()` now also acts on these violations (sends the lower-altitude aircraft
  into a hold; ties broken by id), same pattern as the existing same-route resolution.
- Tests: `src/traffic.test.ts` `TrafficManager real lateral/vertical separation (geomath)` describe
  block (5 new tests) — flags a real cross-route conflict, does not flag laterally-close-but-
  vertically-separated or vertically-close-but-laterally-separated pairs, skips aircraft with no
  position set, and proves `autoResolveConflicts` acts on a lateral conflict the same way it acts
  on a same-route one. Test count: 55 (was 50).
- Live demo (`docs/demo.js`/`docs/index.html`): both aircraft now carry a real lat/lon projected
  east from a fixed reference point (documented simplification: heading changes during a hold
  aren't reflected in lat/lon here). Added a "Force real lateral conflict" button
  (`window.demo.forceLateralConflict()`) that snaps AW2's `distanceTraveledNm`/altitude to AW1's,
  which keeps their computed positions together long enough for the next tick's real
  `checkLateralSeparation()` to report a violation and `autoResolveConflicts` to send one into a
  hold — verified live (see Verification below).

### Verification (addendum)

- `npm run typecheck` — clean (confirms geomath's raw-`.ts` import resolves under this repo's
  existing `Bundler` moduleResolution).
- `npm test` — 55/55 passing.
- `npm run build` — clean; confirmed via `grep geomath dist/traffic.js` that the dependency is
  fully inlined (no bare specifier left in the compiled output).
- **Real bug caught by live verification, not assumed**: the first build attempt left a bare
  `import "@avioweave/geomath"` in `dist/traffic.js` (tsup's default external-dependency
  behavior), which loaded fine under Node/vitest (node_modules resolves it) but threw
  `Failed to resolve module specifier "@avioweave/geomath"` in the actual browser demo — caught by
  loading the live page in a real headless browser and checking console errors, not by unit tests
  alone. Fixed with `tsup.config.ts`'s `noExternal`, rebuilt, and re-verified clean.
- Live demo re-verified in a real headless browser after the fix: loaded
  `http://127.0.0.1:<port>/docs/` over a local static server, confirmed `window.demo` initializes
  with zero console errors, stepped 200 simulated seconds (both aircraft airborne), called the
  real `window.demo.forceLateralConflict()` (both via the JS API and via a genuine UI button
  click), and confirmed from actual runtime snapshots that `checkLateralSeparation()` reports a
  real violation (`lateralSeparationNm: 0, verticalSeparationFt: ~60-90`) and that one aircraft
  genuinely enters `phase: 'hold'` within the next few ticks — the real wired-in
  `@avioweave/geomath` consumer working end-to-end, not a scripted twin.
- Fixed a real, separate latent bug in `scripts/build-docs.mjs` found during this same
  verification pass: it copied `dist/*.js`/`*.js.map` into `docs/src/` by name but never cleared
  `docs/src/` first, so tsup's content-hashed shared-chunk filenames
  (`chunk-<HASH>.js`) from a PREVIOUS build were left behind as orphaned dead files whenever a
  rebuild happened to produce different chunk hashes (confirmed two genuinely stale chunk files —
  `chunk-TPAUWFFD.js`, `chunk-WIWMNZCX.js` — were still sitting in `docs/src/` from before this
  session's changes, unreferenced by any current `docs/src/*.js`). Fixed by clearing `docs/src/`
  before every copy; re-ran and confirmed the stale files are now actually deleted.

## Open question for Lewis

- `@avioweave/geomath`'s git dependency resolves over `git+https://...` in `package.json`, but in
  this environment `npm install` actually negotiated it over SSH (`git+ssh://git@github.com/...`
  in the resulting `package-lock.json`) rather than pure HTTPS. That worked here (this environment
  has working GitHub SSH access), but a genuinely fresh clone/CI environment with no SSH key
  configured for GitHub could fail where an HTTPS-only resolution wouldn't. Worth deciding whether
  this org wants a lockfile-pinned HTTPS tarball URL instead of a bare git dependency for
  `geomath`-style raw-source packages, or whether SSH-only is an acceptable standing assumption
  for this org's CI/dev environments. Not fixed here since it's a policy call, not a bug.

## Verification

- `npm run typecheck` — clean.
- `npm test` — 50/50 passing (38 pre-existing + 12 new: 5 `HoldingPatternHold`,
  5 `Navigator` hold/missed-approach/divert, 2 `TrafficManager` conflict
  resolution).
- `npm run build` && `cp dist/*.js dist/*.js.map docs/src/` — docs/src kept in
  sync with the real compiled library (no stale chunk files left behind).
- Live demo verified in a real headless browser against a local static
  server (not just "should work"): stepped the simulation hundreds of real
  1-second ticks and confirmed, from actual runtime state snapshots (not
  assumed), that: (a) the trailing aircraft enters `hold` when
  `autoResolveConflicts` trips a same-route separation violation and later
  resumes its route; (b) "Force go-around" reliably drives an approaching
  aircraft through `approach -> missed-approach -> hold -> approach ->
  complete`; (c) both aircraft reach `complete` with no console errors.

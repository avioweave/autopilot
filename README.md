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

Scaffold only as of 2026-12-31. See `avioweave/avioweave` tracker.

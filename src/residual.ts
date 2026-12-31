/**
 * Learned residual-correction layer — STUB / EXTENSION POINT, NOT BUILT.
 *
 * Intent (per the repo README's scope section): a *small* net, trained on
 * logged path-error data, that corrects one narrow regime where the
 * hand-tuned PID laws in `control.ts` look stiff (e.g. flare timing
 * variance per aircraft weight class, gust-response smoothing). It is a
 * residual ADDED on top of the classical control law's output, never a
 * replacement for it -- the classical laws must keep working standalone
 * with this module absent entirely.
 *
 * This file exists only to document the interface shape so `navigator.ts`
 * (or a future caller) can be written against a stable contract later,
 * without implying any of it works yet. It deliberately throws rather than
 * silently no-op'ing, so a caller can't accidentally believe a residual
 * correction is being applied when none is implemented.
 *
 * Blocked on `avioweave/minds` landing first (the shared small-model
 * training/inference substrate this would be built on). Do not implement
 * against an ad-hoc net here -- wait for that package and depend on it,
 * the same way `control.ts`/`navigator.ts` depend on nothing but plain
 * math today.
 */

/** One hold mode's raw command, before any residual correction. */
export interface ResidualInput {
  /** Which hold mode produced `baseCommand` (e.g. 'heading', 'altitude', 'airspeed', 'glideslope'). */
  mode: 'heading' | 'altitude' | 'airspeed' | 'glideslope';
  /** The classical PID law's own output for this tick (bank deg, vertical speed fpm, throttle, ...). */
  baseCommand: number;
  /** Whatever state/context the trained model would need (left loose on purpose -- shape depends on avioweave/minds' actual input contract once it exists). */
  context: Record<string, number>;
}

export interface ResidualCorrection {
  /** Additive correction to apply on top of `baseCommand`. */
  delta: number;
  /** Model confidence/weight in [0, 1] if the residual model reports one; callers should scale `delta` by this rather than applying it at full strength unconditionally. */
  confidence?: number;
}

/**
 * Extension-point interface a future `avioweave/minds`-backed
 * implementation should satisfy. `navigator.ts` does not call this today
 * — wiring it in is future work, gated on `minds` existing.
 */
export interface ResidualCorrector {
  correct(input: ResidualInput): ResidualCorrection;
}

/**
 * Explicit "not implemented yet" stand-in. Throws on use so it can never
 * be mistaken for a working no-op correction (which would quietly hide
 * the fact that nothing is being applied). Exists purely so the
 * `ResidualCorrector` interface above has at least one concrete,
 * type-checked implementer to compile against.
 */
export class UnimplementedResidualCorrector implements ResidualCorrector {
  correct(_input: ResidualInput): ResidualCorrection {
    throw new Error(
      'Residual-correction layer is a documented extension point, not implemented. ' +
        'It depends on avioweave/minds landing first -- see src/residual.ts.',
    );
  }
}

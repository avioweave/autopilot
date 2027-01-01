/**
 * Classical PID-based flight control laws.
 *
 * This is the "autopilot core": heading hold, altitude hold, airspeed hold,
 * and ILS glideslope/localizer intercept. It is deliberately NOT a neural
 * net — it is the same discrete PID math real autopilots use, chosen so the
 * system is correct and debuggable before any learned layer is added on top
 * (see src/residual.ts for that future extension point).
 */

/** A single PID gain set plus output/integral limits. */
export interface PidGains {
  kp: number;
  ki: number;
  kd: number;
  /** Minimum command output (clamped). */
  outMin: number;
  /** Maximum command output (clamped). */
  outMax: number;
  /**
   * Maximum magnitude of the accumulated integral term's *contribution* to
   * the output (anti-windup clamp), in output units. Defaults to outMax.
   */
  integralLimit?: number;
}

/** One PID step's result, useful for tests/telemetry. */
export interface PidStepResult {
  output: number;
  proportional: number;
  integral: number;
  derivative: number;
  /** True if the output was clamped to outMin/outMax this step. */
  saturated: boolean;
}

/**
 * A textbook discrete PID controller with derivative-on-measurement
 * (avoids derivative kick on setpoint changes) and conditional
 * anti-windup (integral stops accumulating further while saturated).
 */
export class PidController {
  readonly gains: PidGains;
  private integralAccum = 0;
  private lastMeasurement: number | undefined;
  private lastError = 0;

  constructor(gains: PidGains) {
    this.gains = { ...gains, integralLimit: gains.integralLimit ?? gains.outMax };
  }

  reset(): void {
    this.integralAccum = 0;
    this.lastMeasurement = undefined;
    this.lastError = 0;
  }

  /**
   * Advance the controller by `dt` seconds given the current error
   * (setpoint - measurement) and, optionally, the raw measurement (used
   * for derivative-on-measurement). If `measurement` is omitted, falls
   * back to derivative-on-error.
   */
  step(error: number, dt: number, measurement?: number): PidStepResult {
    if (dt <= 0) {
      throw new RangeError(`PidController.step: dt must be > 0, got ${dt}`);
    }
    const { kp, ki, kd, outMin, outMax, integralLimit = outMax } = this.gains;

    const proportional = kp * error;

    // Tentatively integrate, then clamp the integral's *output contribution*
    // so a saturated actuator can't wind the integrator up without bound.
    const tentativeIntegralAccum = this.integralAccum + error * dt;
    const tentativeIntegralOut = ki * tentativeIntegralAccum;
    const integralLimitAbs = Math.abs(integralLimit);
    const integralOut = clamp(tentativeIntegralOut, -integralLimitAbs, integralLimitAbs);
    // Only commit the accumulation if it didn't need clamping (classic
    // conditional anti-windup), or if it's moving back toward zero.
    const movingTowardZero = Math.abs(tentativeIntegralOut) < Math.abs(this.gains.ki * this.integralAccum) + 1e-12;
    if (integralOut === tentativeIntegralOut || movingTowardZero) {
      this.integralAccum = tentativeIntegralAccum;
    }

    let derivativeRaw: number;
    if (measurement !== undefined && this.lastMeasurement !== undefined) {
      derivativeRaw = -(measurement - this.lastMeasurement) / dt;
    } else {
      derivativeRaw = (error - this.lastError) / dt;
    }
    const derivative = kd * derivativeRaw;

    const rawOutput = proportional + integralOut + derivative;
    const output = clamp(rawOutput, outMin, outMax);
    const saturated = output !== rawOutput;

    this.lastError = error;
    if (measurement !== undefined) this.lastMeasurement = measurement;

    return { output, proportional, integral: integralOut, derivative, saturated };
  }
}

export function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

/** Wrap a heading-style error to the shortest signed path in [-180, 180]. */
export function wrapHeadingErrorDeg(target: number, current: number): number {
  let diff = (target - current) % 360;
  if (diff > 180) diff -= 360;
  if (diff < -180) diff += 360;
  return diff;
}

// ---------------------------------------------------------------------------
// Heading hold
// ---------------------------------------------------------------------------

export interface HeadingHoldOptions {
  /** Max commanded bank angle, degrees. */
  maxBankDeg?: number;
  gains?: Partial<PidGains>;
}

/**
 * Heading hold: commands a bank angle (degrees, positive = right) to drive
 * heading error to zero. Downstream (the sim's own flight dynamics) is
 * expected to turn commanded bank into an actual turn rate; see
 * `simulateHeadingPlant` in the tests for the simple plant used to prove
 * convergence here.
 */
export class HeadingHold {
  private readonly pid: PidController;
  readonly maxBankDeg: number;

  constructor(options: HeadingHoldOptions = {}) {
    this.maxBankDeg = options.maxBankDeg ?? 25;
    this.pid = new PidController({
      kp: 1.8,
      ki: 0.08,
      kd: 0.6,
      outMin: -this.maxBankDeg,
      outMax: this.maxBankDeg,
      ...options.gains,
    });
  }

  reset(): void {
    this.pid.reset();
  }

  /** @returns commanded bank angle in degrees, positive = roll right. */
  update(targetHeadingDeg: number, currentHeadingDeg: number, dt: number): number {
    const error = wrapHeadingErrorDeg(targetHeadingDeg, currentHeadingDeg);
    return this.pid.step(error, dt, currentHeadingDeg).output;
  }
}

// ---------------------------------------------------------------------------
// Altitude hold
// ---------------------------------------------------------------------------

export interface AltitudeHoldOptions {
  /** Max commanded vertical speed, feet/minute. */
  maxVerticalSpeedFpm?: number;
  gains?: Partial<PidGains>;
}

/**
 * Altitude hold: commands a target vertical speed (ft/min, positive = up)
 * to drive altitude error to zero. This is the standard "pitch for
 * vertical speed, power for altitude" style command used by real
 * autopilots in ALT-hold mode, simplified to one loop.
 */
export class AltitudeHold {
  private readonly pid: PidController;
  readonly maxVerticalSpeedFpm: number;

  constructor(options: AltitudeHoldOptions = {}) {
    this.maxVerticalSpeedFpm = options.maxVerticalSpeedFpm ?? 1000;
    this.pid = new PidController({
      kp: 45,
      ki: 1.2,
      kd: 90,
      outMin: -this.maxVerticalSpeedFpm,
      outMax: this.maxVerticalSpeedFpm,
      ...options.gains,
    });
  }

  reset(): void {
    this.pid.reset();
  }

  /** @returns commanded vertical speed in feet/minute. */
  update(targetAltitudeFt: number, currentAltitudeFt: number, dt: number): number {
    const error = targetAltitudeFt - currentAltitudeFt;
    return this.pid.step(error, dt, currentAltitudeFt).output;
  }
}

// ---------------------------------------------------------------------------
// Airspeed hold
// ---------------------------------------------------------------------------

export interface AirspeedHoldOptions {
  /** Throttle command range, unitless [0, 1] by default. */
  minThrottle?: number;
  maxThrottle?: number;
  gains?: Partial<PidGains>;
}

/** Airspeed hold: commands throttle [0, 1] to drive airspeed error to zero. */
export class AirspeedHold {
  private readonly pid: PidController;
  readonly minThrottle: number;
  readonly maxThrottle: number;

  constructor(options: AirspeedHoldOptions = {}) {
    this.minThrottle = options.minThrottle ?? 0;
    this.maxThrottle = options.maxThrottle ?? 1;
    const range = this.maxThrottle - this.minThrottle;
    this.pid = new PidController({
      kp: 0.02 * range,
      ki: 0.004 * range,
      kd: 0.01 * range,
      // The PID output is a *correction* added to baseThrottle, so it
      // needs its own symmetric authority spanning the full throttle
      // range in either direction -- not the (asymmetric) throttle range
      // itself, or a correction near maxThrottle could never bring
      // throttle down near minThrottle once added to a non-zero base.
      outMin: -range,
      outMax: range,
      ...options.gains,
    });
  }

  reset(): void {
    this.pid.reset();
  }

  /** @returns commanded throttle, clamped to [minThrottle, maxThrottle]. */
  update(targetAirspeedKt: number, currentAirspeedKt: number, dt: number, baseThrottle = 0.5): number {
    const error = targetAirspeedKt - currentAirspeedKt;
    const correction = this.pid.step(error, dt, currentAirspeedKt).output;
    return clamp(baseThrottle + correction, this.minThrottle, this.maxThrottle);
  }
}

// ---------------------------------------------------------------------------
// ILS glideslope / localizer intercept
// ---------------------------------------------------------------------------

export interface GlideslopeState {
  /** Lateral deviation from the extended runway centerline, degrees (localizer), positive = right of course. */
  localizerDeviationDeg: number;
  /** Vertical deviation from the glidepath, degrees (positive = above glidepath, needs to descend). */
  glideslopeDeviationDeg: number;
}

export interface GlideslopeCommand {
  /** Commanded bank angle, degrees, to correct localizer deviation. */
  bankDeg: number;
  /** Commanded vertical speed, feet/minute, to correct glideslope deviation. */
  verticalSpeedFpm: number;
  /** True once both deviations are inside capture tolerance (on the beam). */
  captured: boolean;
}

export interface GlideslopeHoldOptions {
  maxBankDeg?: number;
  maxVerticalSpeedFpm?: number;
  /** Deviation (degrees) inside which the beam counts as "captured". */
  captureToleranceDeg?: number;
  localizerGains?: Partial<PidGains>;
  glideslopeGains?: Partial<PidGains>;
}

/**
 * ILS glideslope + localizer intercept/track. Two independent PID loops
 * (lateral localizer -> bank, vertical glideslope -> vertical speed) drive
 * deviation to zero; `captured` reports when the aircraft is established
 * on the beam within tolerance, which is what `navigator.ts` uses to know
 * when to transition from "intercept" to "on approach".
 */
export class GlideslopeHold {
  private readonly localizerPid: PidController;
  private readonly glideslopePid: PidController;
  readonly captureToleranceDeg: number;

  constructor(options: GlideslopeHoldOptions = {}) {
    const maxBankDeg = options.maxBankDeg ?? 20;
    const maxVerticalSpeedFpm = options.maxVerticalSpeedFpm ?? 800;
    this.captureToleranceDeg = options.captureToleranceDeg ?? 0.15;

    this.localizerPid = new PidController({
      kp: 12,
      ki: 0.3,
      kd: 5,
      outMin: -maxBankDeg,
      outMax: maxBankDeg,
      ...options.localizerGains,
    });
    this.glideslopePid = new PidController({
      kp: 350,
      ki: 8,
      kd: 120,
      outMin: -maxVerticalSpeedFpm,
      outMax: maxVerticalSpeedFpm,
      ...options.glideslopeGains,
    });
  }

  reset(): void {
    this.localizerPid.reset();
    this.glideslopePid.reset();
  }

  update(state: GlideslopeState, dt: number): GlideslopeCommand {
    // Deviation is already "error" (0 = on course), so error-for-PID is
    // the negative of deviation (drive deviation to zero): right-of-course
    // -> negative (left) bank command; above-glidepath -> negative
    // (descending) vertical-speed command.
    const bank = this.localizerPid.step(-state.localizerDeviationDeg, dt).output;
    const verticalSpeed = this.glideslopePid.step(-state.glideslopeDeviationDeg, dt).output;
    const captured =
      Math.abs(state.localizerDeviationDeg) <= this.captureToleranceDeg &&
      Math.abs(state.glideslopeDeviationDeg) <= this.captureToleranceDeg;
    return { bankDeg: bank, verticalSpeedFpm: verticalSpeed, captured };
  }
}

// ---------------------------------------------------------------------------
// Holding pattern (racetrack)
// ---------------------------------------------------------------------------

/** Which leg of the racetrack the hold is currently flying. */
export type HoldLeg = 'outboundTurn' | 'outbound' | 'inboundTurn' | 'inbound';

export interface HoldingPatternOptions {
  /** Course flown on the inbound leg (toward the holding fix), degrees true. */
  inboundCourseDeg: number;
  /** Standard holds turn right; some procedures specify left-hand holds. */
  turnDirection?: 'right' | 'left';
  /** Length of the timed outbound/inbound straight legs, seconds (1 min below 14,000ft is standard). */
  legDurationSec?: number;
  maxBankDeg?: number;
  /** Degrees of turn remaining below which a turn leg is considered complete. */
  turnCompleteToleranceDeg?: number;
}

export interface HoldingPatternCommand {
  /** Commanded bank angle, degrees, positive = roll right. */
  bankDeg: number;
  leg: HoldLeg;
  /** Number of full racetracks (outbound + inbound) completed so far. */
  lapsCompleted: number;
}

/**
 * Classical racetrack holding pattern: turn outbound away from the fix,
 * fly a timed outbound leg, turn back inbound, fly a timed inbound leg,
 * repeat. Turns are commanded in a fixed direction (not "shortest path",
 * unlike HeadingHold) because real holds always turn the same way every
 * lap. This is heading/time based only -- it does not know the fix's
 * actual position, matching the rest of this repo's plant-agnostic style
 * (the caller's own flight-dynamics integration is what actually moves the
 * aircraft); wind drift on the straight legs is a known simplification,
 * see README.
 */
export class HoldingPatternHold {
  readonly inboundCourseDeg: number;
  readonly outboundCourseDeg: number;
  readonly turnDirection: 'right' | 'left';
  readonly legDurationSec: number;
  readonly maxBankDeg: number;
  readonly turnCompleteToleranceDeg: number;
  // A hold always begins by turning away from the fix onto the outbound leg.
  private leg: HoldLeg = 'outboundTurn';
  private legElapsedSec = 0;
  private lapsCompleted = 0;

  constructor(options: HoldingPatternOptions) {
    this.inboundCourseDeg = ((options.inboundCourseDeg % 360) + 360) % 360;
    this.outboundCourseDeg = (this.inboundCourseDeg + 180) % 360;
    this.turnDirection = options.turnDirection ?? 'right';
    this.legDurationSec = options.legDurationSec ?? 60;
    this.maxBankDeg = options.maxBankDeg ?? 25;
    this.turnCompleteToleranceDeg = options.turnCompleteToleranceDeg ?? 3;
  }

  reset(): void {
    this.leg = 'outboundTurn';
    this.legElapsedSec = 0;
    this.lapsCompleted = 0;
  }

  getLeg(): HoldLeg {
    return this.leg;
  }

  getLapsCompleted(): number {
    return this.lapsCompleted;
  }

  /** Degrees still to turn in `turnDirection` to reach `targetHeadingDeg`. */
  private remainingTurnDeg(currentHeadingDeg: number, targetHeadingDeg: number): number {
    const cur = ((currentHeadingDeg % 360) + 360) % 360;
    const tgt = ((targetHeadingDeg % 360) + 360) % 360;
    return this.turnDirection === 'right' ? (tgt - cur + 360) % 360 : (cur - tgt + 360) % 360;
  }

  update(currentHeadingDeg: number, dt: number): HoldingPatternCommand {
    const sign = this.turnDirection === 'right' ? 1 : -1;

    if (this.leg === 'outboundTurn' || this.leg === 'inboundTurn') {
      const target = this.leg === 'outboundTurn' ? this.outboundCourseDeg : this.inboundCourseDeg;
      const remaining = this.remainingTurnDeg(currentHeadingDeg, target);
      if (remaining <= this.turnCompleteToleranceDeg) {
        this.leg = this.leg === 'outboundTurn' ? 'outbound' : 'inbound';
        this.legElapsedSec = 0;
        if (this.leg === 'inbound') this.lapsCompleted += 1;
        return { bankDeg: 0, leg: this.leg, lapsCompleted: this.lapsCompleted };
      }
      // Proportional roll-out as the turn nears completion, floored so the
      // turn doesn't stall out arbitrarily close to the target heading.
      const bank = sign * clamp(Math.max(remaining * 1.5, 8), 0, this.maxBankDeg);
      return { bankDeg: bank, leg: this.leg, lapsCompleted: this.lapsCompleted };
    }

    // Straight legs: wings level, timed.
    this.legElapsedSec += dt;
    if (this.legElapsedSec >= this.legDurationSec) {
      this.leg = this.leg === 'outbound' ? 'inboundTurn' : 'outboundTurn';
      this.legElapsedSec = 0;
    }
    return { bankDeg: 0, leg: this.leg, lapsCompleted: this.lapsCompleted };
  }
}

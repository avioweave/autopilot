// src/control.ts
var PidController = class {
  gains;
  integralAccum = 0;
  lastMeasurement;
  lastError = 0;
  constructor(gains) {
    this.gains = { ...gains, integralLimit: gains.integralLimit ?? gains.outMax };
  }
  reset() {
    this.integralAccum = 0;
    this.lastMeasurement = void 0;
    this.lastError = 0;
  }
  /**
   * Advance the controller by `dt` seconds given the current error
   * (setpoint - measurement) and, optionally, the raw measurement (used
   * for derivative-on-measurement). If `measurement` is omitted, falls
   * back to derivative-on-error.
   */
  step(error, dt, measurement) {
    if (dt <= 0) {
      throw new RangeError(`PidController.step: dt must be > 0, got ${dt}`);
    }
    const { kp, ki, kd, outMin, outMax, integralLimit = outMax } = this.gains;
    const proportional = kp * error;
    const tentativeIntegralAccum = this.integralAccum + error * dt;
    const tentativeIntegralOut = ki * tentativeIntegralAccum;
    const integralLimitAbs = Math.abs(integralLimit);
    const integralOut = clamp(tentativeIntegralOut, -integralLimitAbs, integralLimitAbs);
    const movingTowardZero = Math.abs(tentativeIntegralOut) < Math.abs(this.gains.ki * this.integralAccum) + 1e-12;
    if (integralOut === tentativeIntegralOut || movingTowardZero) {
      this.integralAccum = tentativeIntegralAccum;
    }
    let derivativeRaw;
    if (measurement !== void 0 && this.lastMeasurement !== void 0) {
      derivativeRaw = -(measurement - this.lastMeasurement) / dt;
    } else {
      derivativeRaw = (error - this.lastError) / dt;
    }
    const derivative = kd * derivativeRaw;
    const rawOutput = proportional + integralOut + derivative;
    const output = clamp(rawOutput, outMin, outMax);
    const saturated = output !== rawOutput;
    this.lastError = error;
    if (measurement !== void 0) this.lastMeasurement = measurement;
    return { output, proportional, integral: integralOut, derivative, saturated };
  }
};
function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}
function wrapHeadingErrorDeg(target, current) {
  let diff = (target - current) % 360;
  if (diff > 180) diff -= 360;
  if (diff < -180) diff += 360;
  return diff;
}
var HeadingHold = class {
  pid;
  maxBankDeg;
  constructor(options = {}) {
    this.maxBankDeg = options.maxBankDeg ?? 25;
    this.pid = new PidController({
      kp: 1.8,
      ki: 0.08,
      kd: 0.6,
      outMin: -this.maxBankDeg,
      outMax: this.maxBankDeg,
      ...options.gains
    });
  }
  reset() {
    this.pid.reset();
  }
  /** @returns commanded bank angle in degrees, positive = roll right. */
  update(targetHeadingDeg, currentHeadingDeg, dt) {
    const error = wrapHeadingErrorDeg(targetHeadingDeg, currentHeadingDeg);
    return this.pid.step(error, dt, currentHeadingDeg).output;
  }
};
var AltitudeHold = class {
  pid;
  maxVerticalSpeedFpm;
  constructor(options = {}) {
    this.maxVerticalSpeedFpm = options.maxVerticalSpeedFpm ?? 1e3;
    this.pid = new PidController({
      kp: 45,
      ki: 1.2,
      kd: 90,
      outMin: -this.maxVerticalSpeedFpm,
      outMax: this.maxVerticalSpeedFpm,
      ...options.gains
    });
  }
  reset() {
    this.pid.reset();
  }
  /** @returns commanded vertical speed in feet/minute. */
  update(targetAltitudeFt, currentAltitudeFt, dt) {
    const error = targetAltitudeFt - currentAltitudeFt;
    return this.pid.step(error, dt, currentAltitudeFt).output;
  }
};
var AirspeedHold = class {
  pid;
  minThrottle;
  maxThrottle;
  constructor(options = {}) {
    this.minThrottle = options.minThrottle ?? 0;
    this.maxThrottle = options.maxThrottle ?? 1;
    const range = this.maxThrottle - this.minThrottle;
    this.pid = new PidController({
      kp: 0.02 * range,
      ki: 4e-3 * range,
      kd: 0.01 * range,
      // The PID output is a *correction* added to baseThrottle, so it
      // needs its own symmetric authority spanning the full throttle
      // range in either direction -- not the (asymmetric) throttle range
      // itself, or a correction near maxThrottle could never bring
      // throttle down near minThrottle once added to a non-zero base.
      outMin: -range,
      outMax: range,
      ...options.gains
    });
  }
  reset() {
    this.pid.reset();
  }
  /** @returns commanded throttle, clamped to [minThrottle, maxThrottle]. */
  update(targetAirspeedKt, currentAirspeedKt, dt, baseThrottle = 0.5) {
    const error = targetAirspeedKt - currentAirspeedKt;
    const correction = this.pid.step(error, dt, currentAirspeedKt).output;
    return clamp(baseThrottle + correction, this.minThrottle, this.maxThrottle);
  }
};
var GlideslopeHold = class {
  localizerPid;
  glideslopePid;
  captureToleranceDeg;
  constructor(options = {}) {
    const maxBankDeg = options.maxBankDeg ?? 20;
    const maxVerticalSpeedFpm = options.maxVerticalSpeedFpm ?? 800;
    this.captureToleranceDeg = options.captureToleranceDeg ?? 0.15;
    this.localizerPid = new PidController({
      kp: 12,
      ki: 0.3,
      kd: 5,
      outMin: -maxBankDeg,
      outMax: maxBankDeg,
      ...options.localizerGains
    });
    this.glideslopePid = new PidController({
      kp: 350,
      ki: 8,
      kd: 120,
      outMin: -maxVerticalSpeedFpm,
      outMax: maxVerticalSpeedFpm,
      ...options.glideslopeGains
    });
  }
  reset() {
    this.localizerPid.reset();
    this.glideslopePid.reset();
  }
  update(state, dt) {
    const bank = this.localizerPid.step(-state.localizerDeviationDeg, dt).output;
    const verticalSpeed = this.glideslopePid.step(-state.glideslopeDeviationDeg, dt).output;
    const captured = Math.abs(state.localizerDeviationDeg) <= this.captureToleranceDeg && Math.abs(state.glideslopeDeviationDeg) <= this.captureToleranceDeg;
    return { bankDeg: bank, verticalSpeedFpm: verticalSpeed, captured };
  }
};

export {
  PidController,
  clamp,
  wrapHeadingErrorDeg,
  HeadingHold,
  AltitudeHold,
  AirspeedHold,
  GlideslopeHold
};
//# sourceMappingURL=chunk-WAVBLX65.js.map
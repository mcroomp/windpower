const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));

/** Small AC_PID-style subset: target/error/D filters, PID + FF, and anti-windup. */
export class DemoRateController {
  desired = 0;
  p = 0;
  i = 0;
  d = 0;
  ff = 0;
  output = 0;
  limited = false;
  private error = 0;
  private derivative = 0;
  private excess = 0;

  constructor(
    private readonly axis: "RLL" | "PIT" | "YAW",
    private readonly parameter: (name: string) => number,
  ) {}

  reset(): void {
    this.desired = this.p = this.i = this.d = this.ff = this.output = 0;
    this.error = this.derivative = this.excess = 0;
    this.limited = false;
  }

  update(target: number, actual: number, dt: number, min: number, max: number, bias = 0): void {
    const param = (suffix: string) => this.parameter(`ATC_RAT_${this.axis}_${suffix}`);
    const filter = (previous: number, value: number, hz: number) =>
      hz > 0 ? previous + (value - previous) * -Math.expm1(-2 * Math.PI * hz * dt) : value;
    this.desired = filter(this.desired, target, param("FLTT"));
    const error = filter(this.error, this.desired - actual, param("FLTE"));
    if (dt > 0) {
      this.derivative = filter(this.derivative, (error - this.error) / dt, param("FLTD"));
      // Saturated axes may unwind their I-term, but must not accumulate into the limit.
      if ((!this.limited || error * this.i < 0) && error * this.excess <= 0) {
        this.i = clamp(this.i + param("I") * error * dt, -param("IMAX"), param("IMAX"));
      }
    }
    this.error = error;
    this.p = param("P") * error;
    this.d = param("D") * this.derivative;
    this.ff = this.parameter("ATC_RATE_FF_ENAB") ? param("FF") * this.desired : 0;
    const output = bias + this.p + this.i + this.d + this.ff;
    this.output = clamp(output, min, max);
    this.excess = output - this.output;
    this.limited = false;
  }
}

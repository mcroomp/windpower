import { Euler, Quaternion } from "three";
import { DIAG_KEYS, type DiagKey } from "../diag-array";
import {
  MavAutopilot, MavLandedState, MavModeFlag, MavSeverity, MavState, MavType,
  PidTuningAxis,
} from "../generated/protocol";
import { mavEnum } from "../mav";
import { MOTOR_TO_ROTOR_GEAR_RATIO } from "../vehicle-motion";
import type { JsonObject, MotorStatus, ParameterResult } from "../types";

const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));
const wrap = (value: number) => Math.atan2(Math.sin(value), Math.cos(value));
const quaternion = (roll: number, pitch: number, yaw: number) => {
  const q = new Quaternion().setFromEuler(new Euler(roll, pitch, yaw, "ZYX"));
  return [q.w, q.x, q.y, q.z];
};

/** Deliberately simple bench plant, not a flight controller or flight-physics port. */
export class DemoSimulator {
  armed = false;
  mode = 1;
  motorConnected = true;
  motorControlId = crypto.randomUUID();
  motorSpeed = 0;
  motorTarget = 0;
  motorDeadline = 0;
  motorDirection: "forward" | "reverse" = "forward";
  rotorRpm = 0;
  private roll = 0;
  private pitch = 0;
  private yaw = 0;
  private rollRate = 0;
  private pitchRate = 0;
  private yawRate = 0;
  private yawAcceleration = 0;
  private yawIntegral = 0;
  private yawDesired = 0;
  private yawP = 0;
  private yawI = 0;
  private yawD = 0;
  private yawOutput = 0;
  private anchor = { roll: 0, pitch: 0, yaw: 0 };
  private target = { roll: 0, pitch: 0, yaw: 0 };
  private runupAt: number | null = null;
  private previousMode = 0;
  private setupAt = 0;
  private readonly inputs = new Map<string, { value: number; at: number }>();

  constructor(readonly parameters: Map<string, ParameterResult>) {}

  parameter(name: string): number {
    const parameter = this.parameters.get(name);
    if (!parameter) throw new Error(`Missing simulator parameter ${name}`);
    return parameter.value;
  }

  input(name: string, fallback = 0): number {
    return this.inputs.get(name)?.value ?? fallback;
  }

  setInput(name: string, value: number, time: number): void {
    this.inputs.set(name, { value, at: time });
  }

  arm(armed: boolean, time: number): void {
    this.armed = armed;
    this.runupAt = armed ? time + Math.max(this.parameter("H_RSC_RUNUP_TIME"), this.parameter("H_RSC_RAMP_TIME")) : null;
    if (!armed) {
      this.yawIntegral = 0;
      this.yawOutput = 0;
    }
  }

  capture(): void {
    this.anchor = { roll: this.roll, pitch: this.pitch, yaw: this.yaw };
  }

  motorStatus(time: number): MotorStatus {
    return {
      available: true, connected: this.motorConnected,
      device: this.motorConnected ? "Simulated bench motor" : null,
      device_id: this.motorConnected ? "demo-motor" : null,
      control_id: this.motorConnected ? this.motorControlId : null,
      running: this.motorTarget > 0,
      stopping: this.motorTarget === 0 && this.motorSpeed > 0,
      speed_percent: this.motorSpeed, target_speed_percent: this.motorTarget,
      direction: this.motorDirection,
      command_expires_in_ms: this.motorTarget > 0 ? Math.max(0, (this.motorDeadline - time) * 1000) : null,
      error: null,
    };
  }

  step(dt: number, time: number): string[] {
    const events: string[] = [];
    if (time >= this.motorDeadline && this.motorTarget > 0) {
      this.motorTarget = 0;
      this.motorControlId = crypto.randomUUID();
    }
    this.motorSpeed += clamp(this.motorTarget - this.motorSpeed, -20 * dt, 20 * dt);
    const desiredRpm = this.motorSpeed * 3;
    this.rotorRpm += (desiredRpm - this.rotorRpm) * -Math.expm1(-dt / 0.7);
    if (this.rotorRpm < 0.01) this.rotorRpm = 0;
    if (this.runupAt !== null && time >= this.runupAt) {
      events.push("Heli: runup complete");
      this.runupAt = null;
    }
    const rawesMode = this.parameter("RAWES_MODE");
    if (rawesMode === 6 && this.previousMode !== 6) this.setupAt = time;
    this.previousMode = rawesMode;
    const collective = this.inputs.get("RAWES_COL");
    if (rawesMode === 6 && time - Math.max(this.setupAt, collective?.at ?? 0) > 1) {
      const parameter = this.parameters.get("RAWES_MODE")!;
      this.parameters.set(parameter.name, { ...parameter, value: 0 });
      events.push("RAWES_COL timeout: neutral hold");
    }
    const passive = this.armed && this.mode === 20 && rawesMode === 3;
    this.target = {
      roll: this.anchor.roll + (passive ? this.input("RAWES_ROFF") : 0),
      pitch: this.anchor.pitch + (passive ? this.input("RAWES_POFF") : 0),
      yaw: this.anchor.yaw + (passive ? this.input("RAWES_YOFF") : 0),
    };
    const previousRoll = this.roll;
    const previousPitch = this.pitch;
    const previousYawRate = this.yawRate;
    // The bench restrains roll/pitch; target errors drive swash travel, not free-flight tilt.
    const vibration = passive ? Math.min(1, this.rotorRpm / 120) * 0.004 : 0;
    const frequency = 2 * Math.PI * 1.2;
    const blend = -Math.expm1(-dt / 0.35);
    this.roll += (this.anchor.roll + vibration * Math.sin(time * frequency) - this.roll) * blend;
    this.pitch += (this.anchor.pitch + vibration * Math.cos(time * frequency) - this.pitch) * blend;
    if (dt > 0) {
      this.rollRate = (this.roll - previousRoll) / dt;
      this.pitchRate = (this.pitch - previousPitch) / dt;
    }
    this.yawDesired = passive ? clamp(wrap(this.target.yaw - this.yaw) * 2, -1.5, 1.5) : 0;
    const error = this.yawDesired - this.yawRate;
    this.yawIntegral = passive ? clamp(this.yawIntegral + error * dt, -0.5, 0.5) : 0;
    this.yawP = passive ? this.parameter("ATC_RAT_YAW_P") * error : 0;
    this.yawI = passive ? this.parameter("ATC_RAT_YAW_I") * this.yawIntegral : 0;
    this.yawD = passive ? -this.parameter("ATC_RAT_YAW_D") * this.yawAcceleration : 0;
    const trim = passive ? 0.12 + this.rotorRpm / 3000 : 0;
    this.yawOutput = this.armed ? clamp(trim + this.yawP + this.yawI + this.yawD, 0, 1) : 0;
    const desiredYawRate = passive ? (this.yawOutput - trim) * 8 : 0;
    this.yawRate += (desiredYawRate - this.yawRate) * -Math.expm1(-dt / 0.2);
    if (dt > 0) this.yawAcceleration = (this.yawRate - previousYawRate) / dt;
    this.yaw += this.yawRate * dt;
    return events;
  }

  messages(time: number): Record<string, JsonObject> {
    const rawesMode = this.parameter("RAWES_MODE");
    const passive = this.armed && this.mode === 20 && rawesMode === 3;
    const setup = !this.armed && rawesMode === 6;
    const collective = setup ? this.input("RAWES_COL", 0.5)
      : this.armed && rawesMode !== 0 ? this.input("RAWES_THR", 0.342) : 0.5;
    const cyclicRoll = setup ? this.input("RAWES_RLL") : passive ? clamp((this.target.roll - this.roll) * 2, -0.5, 0.5) : 0;
    const cyclicPitch = setup ? this.input("RAWES_PIT") : passive ? clamp((this.target.pitch - this.pitch) * 2, -0.5, 0.5) : 0;
    const pwm = this.swash(collective, cyclicRoll, cyclicPitch);
    const q = quaternion(this.roll, this.pitch, this.yaw);
    const target = quaternion(this.target.roll, this.target.pitch, this.target.yaw);
    const rollspeed = this.rollRate - this.yawRate * Math.sin(this.pitch);
    const pitchspeed = this.pitchRate * Math.cos(this.roll) + this.yawRate * Math.sin(this.roll) * Math.cos(this.pitch);
    const yawspeed = -this.pitchRate * Math.sin(this.roll) + this.yawRate * Math.cos(this.roll) * Math.cos(this.pitch);
    const diag: Partial<Record<DiagKey, number>> = {
      YFF_T: passive ? 0.12 + this.rotorRpm / 3000 : 0,
      YFF_U: this.yawOutput, YFF_GZ: yawspeed,
      OL_RSP: this.target.roll, OL_PSP: this.target.pitch, OL_YSP: this.target.yaw,
      OL_RER: this.target.roll - this.roll, OL_PER: this.target.pitch - this.pitch,
      OL_YER: wrap(this.target.yaw - this.yaw), OL_COL: collective,
      ANCH_N: 0, ANCH_E: 0, ANCH_D: 0,
    };
    const mask = DIAG_KEYS.reduce((mask, key, index) => key in diag ? mask | (1 << index) : mask, 0);
    return {
      HEARTBEAT: {
        mavtype: mavEnum(MavType.HELICOPTER), autopilot: mavEnum(MavAutopilot.ARDUPILOTMEGA),
        base_mode: this.armed ? `${MavModeFlag.CUSTOM_MODE_ENABLED} | ${MavModeFlag.SAFETY_ARMED}` : MavModeFlag.CUSTOM_MODE_ENABLED,
        custom_mode: this.mode, system_status: mavEnum(this.armed ? MavState.ACTIVE : MavState.STANDBY), mavlink_version: 3,
      },
      ATTITUDE_QUATERNION: {
        time_boot_ms: Math.round(time * 1000), q1: q[0], q2: q[1], q3: q[2], q4: q[3],
        rollspeed, pitchspeed, yawspeed, repr_offset_q: [0, 0, 0, 0],
      },
      ATTITUDE_TARGET: {
        time_boot_ms: Math.round(time * 1000), q: target, thrust: collective,
        body_roll_rate: 0, body_pitch_rate: 0, body_yaw_rate: this.yawDesired, type_mask: "",
      },
      LOCAL_POSITION_NED: { time_boot_ms: Math.round(time * 1000), x: 0, y: 0, z: -4.5, vx: 0, vy: 0, vz: 0 },
      SERVO_OUTPUT_RAW: {
        time_usec: Math.round(time * 1e6), port: 0,
        servo1_raw: pwm[0], servo2_raw: pwm[1], servo3_raw: pwm[2],
        servo8_raw: this.armed ? 1900 : 1100,
        servo9_raw: Math.round(this.parameter("SERVO9_MIN") + this.yawOutput * (this.parameter("SERVO9_MAX") - this.parameter("SERVO9_MIN"))),
      },
      PID_TUNING: {
        axis: mavEnum(PidTuningAxis.YAW), desired: this.yawDesired, achieved: this.yawRate,
        FF: 0, P: this.yawP, I: this.yawI, D: this.yawD, SRate: 0, PDmod: 1,
      },
      RPM: { rpm1: this.rotorRpm * MOTOR_TO_ROTOR_GEAR_RATIO, rpm2: -1 },
      DEBUG_FLOAT_ARRAY: { time_usec: Math.round(time * 1e6), name: "RAWES_DIAG", array_id: 1, data: [mask, ...DIAG_KEYS.map((key) => diag[key] ?? 0)] },
      EXTENDED_SYS_STATE: { landed_state: mavEnum(this.armed && rawesMode !== 0 ? MavLandedState.IN_AIR : MavLandedState.ON_GROUND) },
      BATTERY_STATUS: { id: 0, voltages: [24200, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535], current_battery: Math.round(100 + this.motorSpeed * 6), battery_remaining: 95 },
      ESC_TELEMETRY_9_TO_12: { rpm: [Math.round(this.yawOutput * 15000), 0, 0, 0], current: [Math.round(this.yawOutput * 800), 0, 0, 0], voltage: [2420, 0, 0, 0] },
    };
  }

  text(text: string): JsonObject {
    return { text, severity: mavEnum(MavSeverity.INFO), id: 0, chunk_seq: 0 };
  }

  private swash(collective: number, roll: number, pitch: number): number[] {
    const magnitude = Math.hypot(roll, pitch);
    const limit = this.parameter("H_CYC_MAX") / 4500;
    const scale = magnitude > limit ? limit / magnitude : 1;
    roll *= scale;
    pitch *= scale;
    let c = (this.parameter("H_COL_MIN") - 1000
      + collective * (this.parameter("H_COL_MAX") - this.parameter("H_COL_MIN"))) / 1000;
    if (this.parameter("H_SW_COL_DIR")) c = 1 - c;
    return [
      c + 0.45 * (Math.sqrt(3) / 2 * roll + 0.5 * pitch),
      c + 0.45 * (-Math.sqrt(3) / 2 * roll + 0.5 * pitch),
      c - 0.45 * pitch,
    ].map((value, index) => {
      let output = 2 * value - 1;
      if (this.parameter("H_SW_LIN_SVO")) output = Math.asin(0.766044 * clamp(output, -1, 1)) * 1.145916;
      if (this.parameter(`SERVO${index + 1}_REVERSED`)) output = -output;
      return Math.round(clamp(this.parameter(`SERVO${index + 1}_TRIM`) + 500 * output,
        this.parameter(`SERVO${index + 1}_MIN`), this.parameter(`SERVO${index + 1}_MAX`)));
    });
  }
}

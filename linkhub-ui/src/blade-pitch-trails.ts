import * as THREE from "three";
import type { Airframe } from "./airframe";
import { bladePitchAtAzimuth, type BladePitchState } from "./swashplate";

const TURN = 2 * Math.PI;
const SAMPLES_PER_TURN = 180;
const SAMPLE_ANGLE = TURN / SAMPLES_PER_TURN;
const MAX_POINTS = SAMPLES_PER_TURN + 2;
const MAX_AGE_SECONDS = 4;
const RIBBON_WIDTH_M = 0.016;
const EPSILON = 1e-9;
const SPAN = new THREE.Vector3(1, 0, 0);
const AXLE = new THREE.Vector3(0, 1, 0);

interface Sample {
  distance: number;
  time: number;
  leading: THREE.Vector3;
  trailing: THREE.Vector3;
}

function ribbon(name: string): THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial> {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 6), 3)
    .setUsage(THREE.DynamicDrawUsage));
  geometry.setAttribute("color", new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 8), 4)
    .setUsage(THREE.DynamicDrawUsage));
  const indices: number[] = [];
  for (let index = 0; index < MAX_POINTS - 1; index += 1) {
    const vertex = index * 2;
    indices.push(vertex, vertex + 1, vertex + 2, vertex + 1, vertex + 3, vertex + 2);
  }
  geometry.setIndex(indices);
  geometry.setDrawRange(0, 0);
  const mesh = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({
    vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide,
  }));
  mesh.name = name;
  mesh.frustumCulled = false;
  return mesh;
}

/** Histories live in the non-spinning rotor-hub frame, isolating blade feathering. */
export class BladePitchTrails {
  readonly group = new THREE.Group();
  readonly leading = ribbon("leading-edge-trail");
  readonly trailing = ribbon("trailing-edge-trail");
  private readonly leadingColor = new THREE.Color(0xff3b45);
  private readonly trailingColor = new THREE.Color(0x278cff);
  private readonly leadingTip: THREE.Vector3;
  private readonly trailingTip: THREE.Vector3;
  private readonly samples: Sample[] = [];
  private distance = 0;
  private nextSample = 0;
  private previousPitch: BladePitchState | null = null;
  private previousTime: number | null = null;
  private head: Sample | null = null;

  constructor(airframe: Airframe) {
    const cross = airframe.blades[0]?.getObjectByName("blade-tip-cross");
    if (!(cross instanceof THREE.LineSegments)) throw new Error("Missing blade-tip cross for pitch trails");
    const vertices = cross.geometry.getAttribute("position");
    this.leadingTip = new THREE.Vector3().fromBufferAttribute(vertices, 0).add(cross.position);
    this.trailingTip = new THREE.Vector3().fromBufferAttribute(vertices, 1).add(cross.position);
    const neutral = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(Array.from({ length: SAMPLES_PER_TURN }, (_, index) =>
        this.leadingTip.clone().applyAxisAngle(AXLE, index * SAMPLE_ANGLE))),
      new THREE.LineBasicMaterial({
        color: 0xc4cbd0, transparent: true, opacity: 0.35, depthWrite: false,
      }),
    );
    neutral.name = "neutral-rotor-ring";
    this.group.name = "blade-pitch-trails";
    this.group.position.copy(airframe.rotor.position);
    this.group.add(neutral, this.leading, this.trailing);
    this.group.visible = false;
  }

  update(spin: number, deltaAngle: number, pitch: BladePitchState | null, now: number): boolean {
    if (!pitch) return this.clear();
    const wasVisible = this.group.visible;
    const travelled = Math.abs(deltaAngle);
    const start = this.distance;
    this.distance += travelled;
    if (travelled > 0) {
      const previous = this.previousPitch ?? pitch;
      const previousTime = this.previousTime ?? now;
      while (this.nextSample <= this.distance + EPSILON) {
        const fraction = Math.min(1, (this.nextSample - start) / travelled);
        const interpolated = {
          rollRad: previous.rollRad + (pitch.rollRad - previous.rollRad) * fraction,
          pitchRad: previous.pitchRad + (pitch.pitchRad - previous.pitchRad) * fraction,
          collectiveRad: previous.collectiveRad + (pitch.collectiveRad - previous.collectiveRad) * fraction,
        };
        this.samples.push(this.sample(
          this.nextSample, spin - deltaAngle * (1 - fraction), interpolated,
          previousTime + (now - previousTime) * fraction,
        ));
        this.nextSample += SAMPLE_ANGLE;
      }
      this.head = this.sample(this.distance, spin, pitch, now);
    }
    this.previousPitch = { ...pitch };
    this.previousTime = now;
    while (this.samples.length && (this.distance - this.samples[0]!.distance > TURN + EPSILON
      || now - this.samples[0]!.time >= MAX_AGE_SECONDS)) {
      this.samples.shift();
    }
    if (this.head && now - this.head.time >= MAX_AGE_SECONDS) this.head = null;
    const points = [...this.samples];
    if (this.head && (!points.length || this.head.distance - points.at(-1)!.distance > EPSILON)) {
      points.push(this.head);
    }
    this.write(this.leading, this.leadingColor, points, "leading", now);
    this.write(this.trailing, this.trailingColor, points, "trailing", now);
    this.group.visible = points.length > 1;
    return wasVisible || this.group.visible;
  }

  clear(): boolean {
    const changed = this.group.visible;
    this.samples.length = 0;
    this.distance = this.nextSample = 0;
    this.previousPitch = null;
    this.previousTime = null;
    this.head = null;
    this.leading.geometry.setDrawRange(0, 0);
    this.trailing.geometry.setDrawRange(0, 0);
    this.group.visible = false;
    return changed;
  }

  private sample(distance: number, spin: number, pitch: BladePitchState, time: number): Sample {
    const feather = bladePitchAtAzimuth(pitch, spin);
    return {
      distance, time,
      leading: this.leadingTip.clone().applyAxisAngle(SPAN, feather).applyAxisAngle(AXLE, spin),
      trailing: this.trailingTip.clone().applyAxisAngle(SPAN, feather).applyAxisAngle(AXLE, spin),
    };
  }

  private write(
    mesh: THREE.Mesh, color: THREE.Color, samples: readonly Sample[],
    edge: "leading" | "trailing", now: number,
  ): void {
    const positions = mesh.geometry.getAttribute("position");
    const colors = mesh.geometry.getAttribute("color");
    samples.forEach((sample, index) => {
      const point = sample[edge];
      // Widen inward so the ribbon stays inside the existing swept camera bounds.
      const inner = 1 - RIBBON_WIDTH_M / Math.hypot(point.x, point.z);
      positions.setXYZ(index * 2, point.x, point.y, point.z);
      positions.setXYZ(index * 2 + 1, point.x * inner, point.y, point.z * inner);
      const age = Math.max((this.distance - sample.distance) / TURN, (now - sample.time) / MAX_AGE_SECONDS);
      const alpha = 0.9 * Math.max(0, 1 - age);
      colors.setXYZW(index * 2, color.r, color.g, color.b, alpha);
      colors.setXYZW(index * 2 + 1, color.r, color.g, color.b, alpha);
    });
    positions.needsUpdate = colors.needsUpdate = true;
    mesh.geometry.setDrawRange(0, Math.max(0, samples.length - 1) * 6);
  }
}

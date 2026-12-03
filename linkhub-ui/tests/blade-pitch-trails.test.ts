import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { buildAirframe, updateRotorPose } from "../src/airframe";
import { BladePitchTrails } from "../src/blade-pitch-trails";

const TURN = 2 * Math.PI;
const flat = { rollRad: 0, pitchRad: 0, collectiveRad: 0.2 };

function fixture() {
  const airframe = buildAirframe();
  const trails = new BladePitchTrails(airframe);
  airframe.root.add(trails.group);
  const points = (mesh = trails.leading) => {
    const count = mesh.geometry.drawRange.count === 0 ? 0 : mesh.geometry.drawRange.count / 6 + 1;
    return Array.from({ length: count }, (_, index) =>
      new THREE.Vector3().fromBufferAttribute(mesh.geometry.getAttribute("position"), index * 2));
  };
  return { airframe, trails, points };
}

describe("blade pitch ribbons", () => {
  it.each([0.25, -0.25])("draws separated level rings for collective %s, around a neutral-plane reference", (collectiveRad) => {
    const { trails, points } = fixture();
    trails.update(0, TURN, { ...flat, collectiveRad }, 1);
    const leading = points();
    const trailing = points(trails.trailing);
    expect(leading.length).toBeGreaterThan(170);
    for (let index = 0; index < leading.length; index += 1) {
      expect(leading[index]!.y).toBeCloseTo(0.2 * Math.sin(collectiveRad), 7);
      expect(trailing[index]!.y).toBeCloseTo(-leading[index]!.y, 7);
    }
    const reference = trails.group.getObjectByName("neutral-rotor-ring");
    if (!(reference instanceof THREE.LineLoop)) throw new Error("Missing neutral-plane reference");
    const vertices = reference.geometry.getAttribute("position");
    for (let index = 0; index < vertices.count; index += 1) expect(vertices.getY(index)).toBe(0);
  });

  it.each([1, -1])("shows a once-per-turn cyclic wave with collective offset, rotation sign %s", (direction) => {
    const { trails, points } = fixture();
    const pitch = { rollRad: 0.15, pitchRad: 0.2, collectiveRad: 0.1 };
    trails.update(direction * TURN, direction * TURN, pitch, 1);
    const leading = points();
    const trailing = points(trails.trailing);
    for (const fraction of [0, 0.25, 0.5, 0.75, 1]) {
      const index = Math.round(fraction * (leading.length - 1));
      const azimuth = direction * fraction * TURN;
      const feather = 0.1 + 0.15 * Math.sin(azimuth) + 0.2 * Math.cos(azimuth);
      expect(leading[index]!.y).toBeCloseTo(0.2 * Math.sin(feather), 6);
      expect(trailing[index]!.y).toBeCloseTo(-leading[index]!.y, 6);
    }
  });

  it("preserves historical pitch while the new head follows the actual cross endpoint and vehicle pose", () => {
    const { airframe, trails, points } = fixture();
    trails.update(0.6 * Math.PI, 0.6 * Math.PI, flat, 0.1);
    const old = points();
    const pitch = { rollRad: 0.12, pitchRad: -0.08, collectiveRad: 0.35 };
    const spin = 1.2 * Math.PI;
    updateRotorPose(airframe, spin, pitch);
    airframe.root.position.set(20, 7, -13);
    airframe.root.rotation.set(0.7, -0.4, 1.2);
    trails.update(spin, 0.6 * Math.PI, pitch, 0.2);
    const current = points();
    old.forEach((point, index) => expect(current[index]!.distanceTo(point)).toBeLessThan(1e-7));
    const cross = airframe.blades[0]!.getObjectByName("blade-tip-cross");
    if (!(cross instanceof THREE.LineSegments)) throw new Error("Missing blade-tip cross");
    for (const [mesh, vertex] of [[trails.leading, 0], [trails.trailing, 1]] as const) {
      const actual = cross.localToWorld(new THREE.Vector3().fromBufferAttribute(
        cross.geometry.getAttribute("position"), vertex,
      ));
      const head = trails.group.localToWorld(points(mesh).at(-1)!);
      expect(head.distanceTo(actual)).toBeLessThan(1e-6);
    }
  });

  it("samples a bounded full revolution independently of display frame rate and fades old samples", () => {
    const run = (fps: number) => {
      const result = fixture();
      result.trails.update(0, 0, flat, 0);
      for (let frame = 1; frame <= fps * 2; frame += 1) {
        const time = frame / fps;
        const pitch = { rollRad: time * 0.1, pitchRad: time * 0.05, collectiveRad: 0.2 + time * 0.05 };
        result.trails.update(time * TURN * 2 % TURN, TURN * 2 / fps, pitch, time);
      }
      return result;
    };
    const slow = run(30);
    const fast = run(240);
    const slowPoints = slow.points();
    const fastPoints = fast.points();
    expect(fastPoints.length).toBeGreaterThanOrEqual(180);
    expect(fastPoints.length).toBeLessThanOrEqual(182);
    expect(fastPoints).toHaveLength(slowPoints.length);
    fastPoints.forEach((point, index) => expect(point.distanceTo(slowPoints[index]!)).toBeLessThan(1e-5));
    const colors = fast.trails.leading.geometry.getAttribute("color");
    expect(colors.getW(0)).toBeLessThan(0.01);
    expect(colors.getW((fastPoints.length - 1) * 2)).toBeCloseTo(0.9, 6);
  });

  it("fades stopped trails to nothing and clears unavailable pitch without joining a later run", () => {
    const { trails, points } = fixture();
    trails.update(0, TURN, flat, 1);
    const count = points().length;
    trails.update(0, 0, flat, 1.2);
    expect(trails.leading.geometry.getAttribute("color").getW((count - 1) * 2)).toBeCloseTo(0.855, 6);
    expect(trails.update(0, 0, flat, 5.1)).toBe(true);
    expect(trails.group.visible).toBe(false);
    expect(points()).toEqual([]);
    trails.update(0.3, 0.3, flat, 5.2);
    expect(trails.update(0.3, 0, null, 5.3)).toBe(true);
    expect(points()).toEqual([]);
    trails.update(0.31, 0.01, flat, 5.4);
    expect(points()).toHaveLength(2);
    expect(trails.clear()).toBe(true);
    expect(trails.clear()).toBe(false);
    expect(trails.trailing.geometry.drawRange.count).toBe(0);
  });
});

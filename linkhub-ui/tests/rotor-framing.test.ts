import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { buildAirframe, ROTOR_BOUNDS, updateRotorPose } from "../src/airframe";
import { BladePitchTrails } from "../src/blade-pitch-trails";
import { fitRotorCamera } from "../src/rotor-framing";

function camera(aspect: number): THREE.PerspectiveCamera {
  const result = new THREE.PerspectiveCamera(38, aspect, 0.1, 200);
  result.position.set(7, 5, 8);
  result.lookAt(0, 0.7, 0);
  return result;
}

describe("automatic rotor framing", () => {
  it.each([0.3, 1, 16 / 9, 3])("tightly contains the complete rotor sweep at aspect %s", (aspect) => {
    const view = camera(aspect);
    const { root, rotor } = buildAirframe();
    root.position.set(120, 7, -30);
    for (const [roll, pitch, yaw] of [
      [0, 0, 0], [1.4, -0.5, 0.7], [-0.8, 1.5, -2],
    ] as const) {
      root.rotation.set(roll, pitch, yaw);
      fitRotorCamera(view, rotor);
      let extent = 0;
      let depth = 0;
      for (let index = 0; index < 2048; index += 1) {
        const azimuth = index * 2 * Math.PI / 2048;
        for (const side of [-1, 1]) {
          const point = rotor.localToWorld(new THREE.Vector3(
            ROTOR_BOUNDS.radius * Math.cos(azimuth),
            side * ROTOR_BOUNDS.halfHeight,
            ROTOR_BOUNDS.radius * Math.sin(azimuth),
          )).project(view);
          extent = Math.max(extent, Math.abs(point.x), Math.abs(point.y));
          depth = Math.max(depth, Math.abs(point.z));
        }
      }
      expect(extent).toBeLessThanOrEqual(0.960001);
      expect(extent).toBeGreaterThan(0.9599);
      expect(depth).toBeLessThan(1);
      const center = rotor.getWorldPosition(new THREE.Vector3()).project(view);
      expect(center.x).toBeCloseTo(0, 10);
      expect(center.y).toBeCloseTo(0, 10);
    }
  });

  it("keeps all feathered blade geometry inside the viewport without zooming with rotor spin", () => {
    const view = camera(0.55);
    const airframe = buildAirframe();
    const trails = new BladePitchTrails(airframe);
    airframe.root.add(trails.group);
    airframe.root.rotation.set(0.7, 0.2, -0.5);
    fitRotorCamera(view, airframe.rotor);
    const position = view.position.clone();
    for (let index = 0; index < 12; index += 1) {
      updateRotorPose(airframe, index * Math.PI / 6, {
        rollRad: 0.21, pitchRad: -0.15, collectiveRad: 0.2,
      });
      trails.update(index * Math.PI / 6, Math.PI / 6, {
        rollRad: 0.21, pitchRad: -0.15, collectiveRad: 0.2,
      }, index * 0.1);
      expect(fitRotorCamera(view, airframe.rotor)).toBe(false);
      expect(view.position.distanceTo(position)).toBeLessThan(1e-10);
      let extent = 0;
      for (const group of [airframe.rotor, trails.group]) {
        group.updateWorldMatrix(true, true);
        group.traverse((part) => {
          if (!(part instanceof THREE.Mesh) && !(part instanceof THREE.Line)) return;
          const vertices = part.geometry.getAttribute("position");
          for (let vertex = 0; vertex < vertices.count; vertex += 1) {
            const point = new THREE.Vector3().fromBufferAttribute(vertices, vertex)
              .applyMatrix4(part.matrixWorld).project(view);
            extent = Math.max(extent, Math.abs(point.x), Math.abs(point.y));
          }
        });
      }
      expect(extent).toBeLessThan(0.961);
    }
  });

  it("refits after resize and translation, including extreme portrait aspect ratios", () => {
    const view = camera(2);
    const { root, rotor } = buildAirframe();
    fitRotorCamera(view, rotor);
    const center = rotor.getWorldPosition(new THREE.Vector3());
    const wideDistance = view.position.distanceTo(center);
    view.aspect = 0.01;
    view.updateProjectionMatrix();
    expect(fitRotorCamera(view, rotor)).toBe(true);
    expect(view.position.distanceTo(center)).toBeGreaterThan(wideDistance);
    expect(view.far).toBeGreaterThan(view.position.distanceTo(center) + ROTOR_BOUNDS.radius);
    const before = view.position.clone();
    const offset = new THREE.Vector3(40, 20, -7);
    root.position.add(offset);
    expect(fitRotorCamera(view, rotor)).toBe(true);
    expect(view.position.clone().sub(before).distanceTo(offset)).toBeLessThan(1e-10);
  });
});

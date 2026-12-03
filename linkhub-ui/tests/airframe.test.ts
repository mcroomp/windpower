import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { buildAirframe, ROTOR, ROTOR_BOUNDS, updateRotorPose } from "../src/airframe";
import { VehicleMotion } from "../src/vehicle-motion";

describe("buildAirframe", () => {
  it("feathers collective about each blade span, carrying the blade marks but not the housing", () => {
    const airframe = buildAirframe();
    const pitch = 0.2;
    expect(updateRotorPose(airframe, 0, { rollRad: 0, pitchRad: 0, collectiveRad: pitch })).toBe(true);
    for (const blade of airframe.blades) {
      expect(blade.rotation.x).toBeCloseTo(pitch);
      expect(blade.parent?.rotation.x).toBe(0);
      const leadingEdge = new THREE.Vector3(1, 0, -ROTOR.chordM / 2).applyEuler(blade.rotation);
      expect(leadingEdge.y).toBeGreaterThan(0);
      expect(new THREE.Vector3(1, 0, 0).applyEuler(blade.rotation).toArray()).toEqual([1, 0, 0]);
    }
    const mark = airframe.rotor.getObjectByName("blade-mark-top")!;
    expect(mark.parent).toBe(airframe.blades[0]);
    expect(updateRotorPose(airframe, 0, { rollRad: 0, pitchRad: 0, collectiveRad: pitch })).toBe(false);
    expect(updateRotorPose(airframe, 0, null)).toBe(true);
    expect(airframe.blades.every((blade) => blade.rotation.x === 0)).toBe(true);
  });

  it("varies cyclic feathering with rotor azimuth while keeping collective on every blade", () => {
    const airframe = buildAirframe();
    const state = { rollRad: 0.1, pitchRad: 0.2, collectiveRad: 0.05 };
    for (const [spin, expected] of [
      [0, [0.25, 0.15, -0.15, -0.05]],
      [Math.PI / 2, [0.15, -0.15, -0.05, 0.25]],
    ] as const) {
      updateRotorPose(airframe, spin, state);
      airframe.blades.forEach((blade, index) => {
        expect(blade.rotation.x).toBeCloseTo(expected[index]!);
      });
      expect(airframe.rotor.rotation.y).toBe(spin);
    }
  });

  it("keeps the rotor hub 0.35 m above the bay at the vehicle origin", () => {
    const { root, rotor } = buildAirframe();
    expect(root.position.toArray()).toEqual([0, 0, 0]);
    expect(rotor.position.toArray()).toEqual([0, 0.35, 0]);
    expect(rotor.parent).toBe(root);
  });

  it("spans the rotor definition radius with one arm per blade", () => {
    const { rotor } = buildAirframe();
    const arms = rotor.children.filter((child) => child instanceof THREE.Group);
    expect(arms).toHaveLength(ROTOR.bladeCount);
    const bounds = new THREE.Box3().setFromObject(rotor);
    const reach = Math.max(bounds.max.x, bounds.max.z, -bounds.min.x, -bounds.min.z);
    expect(reach).toBeCloseTo(ROTOR.radiusM, 2);
    expect(bounds.max.y - bounds.min.y).toBeLessThanOrEqual(2 * ROTOR_BOUNDS.halfHeight + 1e-6);
  });

  it("spins only the rotor, leaving the instrument bay stationary", () => {
    const { root, rotor } = buildAirframe();
    const before = new THREE.Box3().setFromObject(root);
    rotor.rotation.y = 0.7;
    rotor.updateMatrixWorld(true);
    const stationary = root.children.filter((child) => child !== rotor);
    expect(stationary.length).toBeGreaterThan(0);
    for (const part of stationary) {
      expect(part.rotation.y).toBe(0);
    }
    const after = new THREE.Box3().setFromObject(root);
    expect(after.min.y).toBeCloseTo(before.min.y, 6);
    expect(after.max.y).toBeCloseTo(before.max.y, 6);
  });

  it("marks one blade with a black dot on each face, inside the blade outline", () => {
    const { rotor } = buildAirframe();
    const marks = rotor.getObjectByName("blade-mark-top");
    const underside = rotor.getObjectByName("blade-mark-bottom");
    expect(marks).toBeDefined();
    expect(underside).toBeDefined();
    let count = 0;
    rotor.traverse((object) => { if (object.name.startsWith("blade-mark")) count += 1; });
    expect(count).toBe(2);
    for (const mark of [marks, underside]) {
      const bounds = new THREE.Box3().setFromObject(mark as THREE.Object3D);
      expect(bounds.min.x).toBeGreaterThan(ROTOR.rootCutoutM);
      expect(bounds.max.x).toBeLessThan(ROTOR.radiusM);
      expect(Math.max(bounds.max.z, -bounds.min.z)).toBeLessThan(ROTOR.chordM / 2);
    }
    expect((marks as THREE.Object3D).position.y).toBeGreaterThan(0);
    expect((underside as THREE.Object3D).position.y).toBeLessThan(0);
  });

  it("returns the bay texture so the scene can dispose it", () => {
    const { textures } = buildAirframe();
    expect(textures).toHaveLength(1);
    expect(textures[0]).toBeInstanceOf(THREE.DataTexture);
  });

  it("centers a two-line cross at each blade tip and feathers it with the blade", () => {
    const airframe = buildAirframe();
    updateRotorPose(airframe, 0, { rollRad: 0.12, pitchRad: -0.06, collectiveRad: 0.1 });
    airframe.root.updateMatrixWorld(true);
    airframe.blades.forEach((blade) => {
      const cross = blade.getObjectByName("blade-tip-cross");
      if (!(cross instanceof THREE.LineSegments)) throw new Error("Missing blade-tip cross");
      expect(cross.parent).toBe(blade);
      const vertices = cross.geometry.getAttribute("position");
      expect(vertices.count).toBe(4);
      const points = Array.from({ length: 4 }, (_, index) =>
        new THREE.Vector3().fromBufferAttribute(vertices, index).applyMatrix4(cross.matrixWorld));
      const center = cross.getWorldPosition(new THREE.Vector3());
      const tip = blade.localToWorld(new THREE.Vector3(ROTOR.radiusM, 0, 0));
      expect(center.distanceTo(tip)).toBeLessThan(1e-10);
      expect(points[0]!.clone().add(points[1]!).multiplyScalar(0.5).distanceTo(tip)).toBeLessThan(1e-10);
      expect(points[2]!.clone().add(points[3]!).multiplyScalar(0.5).distanceTo(tip)).toBeLessThan(1e-10);
      const horizontal = points[1]!.clone().sub(points[0]!).normalize();
      const vertical = points[3]!.clone().sub(points[2]!).normalize();
      expect(horizontal.dot(vertical)).toBeCloseTo(0, 10);
      expect(horizontal.y).toBeCloseTo(-Math.sin(blade.rotation.x), 8);
      expect(vertical.y).toBeCloseTo(Math.cos(blade.rotation.x), 8);
    });
  });

  it("feathers every blade equally for collective without moving the hub or supports", () => {
    const airframe = buildAirframe();
    const pitch = { rollRad: 0, pitchRad: 0, collectiveRad: Math.PI / 12 };
    const supports = airframe.rotor.children.flatMap((arm) => arm.children)
      .filter((part) => !(part instanceof THREE.Group));
    airframe.root.updateMatrixWorld(true);
    const before = supports.map((part) => part.matrixWorld.clone());
    expect(updateRotorPose(airframe, 0, pitch)).toBe(true);
    airframe.root.updateMatrixWorld(true);
    for (const blade of airframe.blades) {
      expect(blade.rotation.x).toBeCloseTo(Math.PI / 12, 10);
      expect(blade.rotation.y).toBe(0);
      expect(blade.rotation.z).toBe(0);
    }
    expect(airframe.root.rotation.toArray()).toEqual([0, 0, 0, "XYZ"]);
    expect(airframe.rotor.rotation.toArray()).toEqual([0, 0, 0, "XYZ"]);
    supports.forEach((part, index) => {
      expect(part.matrixWorld.elements).toEqual(before[index]!.elements);
    });
    expect(airframe.rotor.getObjectByName("blade-mark-top")?.parent).toBe(airframe.blades[0]);
    expect(airframe.rotor.getObjectByName("blade-mark-bottom")?.parent).toBe(airframe.blades[0]);
    expect(updateRotorPose(airframe, 0, pitch)).toBe(false);
  });

  it.each([
    { rollRad: 0.1, pitchRad: 0, expected: [0, 0.1, 0, -0.1] },
    { rollRad: 0, pitchRad: 0.1, expected: [0.1, 0, -0.1, 0] },
  ])("samples cyclic at each blade azimuth: $expected", ({ expected, ...cyclic }) => {
    const airframe = buildAirframe();
    updateRotorPose(airframe, 0, { ...cyclic, collectiveRad: 0.2 });
    airframe.blades.forEach((blade, index) => {
      expect(blade.rotation.x).toBeCloseTo(0.2 + expected[index]!, 10);
    });
    updateRotorPose(airframe, Math.PI / 2, { ...cyclic, collectiveRad: 0.2 });
    airframe.blades.forEach((blade, index) => {
      expect(blade.rotation.x).toBeCloseTo(0.2 + expected[(index + 1) % 4]!, 10);
    });
    expect(airframe.rotor.rotation.y).toBe(Math.PI / 2);
    expect(airframe.rotor.rotation.x).toBe(0);
    expect(airframe.rotor.rotation.z).toBe(0);
  });

  it("keeps the spanwise axis fixed while feathering and clears pitch when swash data is unavailable", () => {
    const airframe = buildAirframe();
    const blade = airframe.blades[0]!;
    const axis = () => new THREE.Vector3(1, 0, 0)
      .applyQuaternion(blade.getWorldQuaternion(new THREE.Quaternion()));
    const normal = () => new THREE.Vector3(0, 1, 0)
      .applyQuaternion(blade.getWorldQuaternion(new THREE.Quaternion()));
    airframe.rotor.rotation.y = 0.7;
    const beforeAxis = axis();
    const beforeNormal = normal();
    updateRotorPose(airframe, 0.7, { rollRad: 0.12, pitchRad: -0.06, collectiveRad: 0.2 });
    expect(axis().distanceTo(beforeAxis)).toBeLessThan(1e-10);
    expect(normal().distanceTo(beforeNormal)).toBeGreaterThan(0.1);
    expect(updateRotorPose(airframe, 0.7, null)).toBe(true);
    for (const part of airframe.blades) expect(part.rotation.x).toBe(0);
  });

  it("points the antenna and black arrow outward on the FRD -X side, perpendicular to the axle, and follows device tilt", () => {
    const { root } = buildAirframe();
    const shaft = root.getObjectByName("antenna-shaft");
    const tip = root.getObjectByName("antenna-tip");
    const arrow = root.getObjectByName("antenna-arrow");
    if (!shaft || !tip || !arrow) {
      throw new Error("Missing antenna geometry");
    }
    const motion = new VehicleMotion();
    for (const pitch of [0, Math.PI / 3]) {
      motion.accept({
        message: "ATTITUDE_QUATERNION",
        fields: { q1: Math.cos(pitch / 2), q2: 0, q3: Math.sin(pitch / 2), q4: 0 },
        direction: "rx", system_id: 1, component_id: 1,
        cursor: "v1:1", received_time: "", received_time_ns: 0,
      }, pitch * 2_000);
      root.quaternion.copy(motion.attitude);
      root.updateMatrixWorld(true);
      const expected = new THREE.Vector3(0, -Math.sin(pitch), Math.cos(pitch));
      const base = arrow.getWorldPosition(new THREE.Vector3());
      const antennaDirection = tip.getWorldPosition(new THREE.Vector3()).sub(base).normalize();
      expect(antennaDirection.distanceTo(expected)).toBeLessThan(1e-10);
      const axleDirection = new THREE.Vector3(0, 1, 0).applyQuaternion(root.quaternion);
      expect(antennaDirection.dot(axleDirection)).toBeCloseTo(0, 10);
      expect(antennaDirection.dot(base.clone().normalize())).toBeCloseTo(1, 10);
      for (const part of [shaft, arrow]) {
        const direction = new THREE.Vector3(0, 1, 0)
          .applyQuaternion(part.getWorldQuaternion(new THREE.Quaternion()));
        expect(direction.distanceTo(expected)).toBeLessThan(1e-10);
      }
      expect(tip.position.distanceTo(arrow.position)).toBeCloseTo(0.09, 10);
    }
  });
});

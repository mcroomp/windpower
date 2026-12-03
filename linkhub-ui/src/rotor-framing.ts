import * as THREE from "three";
import { ROTOR_BOUNDS } from "./airframe";

const VIEWPORT_FILL = 0.96;

export function fitRotorCamera(camera: THREE.PerspectiveCamera, rotor: THREE.Object3D): boolean {
  const center = rotor.getWorldPosition(new THREE.Vector3());
  const axis = new THREE.Vector3(0, 1, 0).transformDirection(rotor.matrixWorld);
  const towardCamera = new THREE.Vector3(0, 0, 1).applyQuaternion(camera.quaternion);
  const right = new THREE.Vector3(1, 0, 0).applyQuaternion(camera.quaternion);
  const up = new THREE.Vector3(0, 1, 0).applyQuaternion(camera.quaternion);
  const tanVertical = Math.tan(THREE.MathUtils.degToRad(camera.getEffectiveFOV()) / 2) * VIEWPORT_FILL;
  const tanHorizontal = tanVertical * camera.aspect;
  const support = (direction: THREE.Vector3): number => {
    const axial = direction.dot(axis);
    return ROTOR_BOUNDS.radius * Math.sqrt(Math.max(0, direction.lengthSq() - axial * axial))
      + ROTOR_BOUNDS.halfHeight * Math.abs(axial);
  };
  let distance = support(towardCamera) + camera.near;
  // Solve the four perspective frustum planes against the complete swept rotor,
  // rather than its current blade positions, so spinning does not pump the zoom.
  for (const sign of [-1, 1]) {
    distance = Math.max(
      distance,
      support(towardCamera.clone().addScaledVector(right, sign / tanHorizontal)),
      support(towardCamera.clone().addScaledVector(up, sign / tanVertical)),
    );
  }
  const position = center.addScaledVector(towardCamera, distance);
  let changed = camera.position.distanceToSquared(position) > 1e-12;
  camera.position.copy(position);
  const far = distance + Math.hypot(ROTOR_BOUNDS.radius, ROTOR_BOUNDS.halfHeight) + camera.near;
  if (far > camera.far) {
    camera.far = far;
    camera.updateProjectionMatrix();
    changed = true;
  }
  camera.updateMatrixWorld();
  return changed;
}

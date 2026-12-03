import * as THREE from "three";
import { buildAirframe, updateRotorPose } from "./airframe";
import { BladePitchTrails } from "./blade-pitch-trails";
import { fitRotorCamera } from "./rotor-framing";
import type { MessageRecord, ParameterResult } from "./types";
import type { TelemetryStore } from "./telemetry";
import { VehicleMotion } from "./vehicle-motion";
import type { TargetDirectionError } from "./vehicle-motion";

export interface VehicleSceneOptions {
  groundHeight?: number;
}

export class VehicleScene {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(38, 1, 0.1, 200);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  private readonly vehicle = new THREE.Group();
  private readonly airframe = buildAirframe();
  private readonly bladeTrails = new BladePitchTrails(this.airframe);
  private readonly targetArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(),
    2,
    0xffd54f,
    0.3,
    0.15,
  );
  private spin = 0;
  private previousFrame = performance.now();
  private animation = 0;
  private dirty = true;
  private observer: ResizeObserver;
  private readonly motion = new VehicleMotion();
  private readonly targetOrigin = new THREE.Vector3();
  private readonly rotorAxis = new THREE.Vector3();
  private readonly previousRotorAxis = new THREE.Vector3(0, 1, 0);
  private readonly unsubscribe: (() => void)[];
  private swashError: string | null = null;

  constructor(
    private readonly container: HTMLElement,
    telemetry: TelemetryStore,
    private readonly reportError: (message: string) => void,
    options: VehicleSceneOptions = {},
  ) {
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.scene.background = new THREE.Color(0x87ceeb);
    container.append(this.renderer.domElement);

    this.camera.position.set(7, 5, 8);
    this.camera.lookAt(0, 0.7, 0);
    this.scene.add(new THREE.HemisphereLight(0xddeeff, 0x202035, 2.2));
    const key = new THREE.DirectionalLight(0xffffff, 2.5);
    key.position.set(4, 8, 6);
    this.scene.add(key);
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(400, 400),
      new THREE.MeshBasicMaterial({ color: 0x579b45, side: THREE.DoubleSide }),
    );
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = options.groundHeight ?? 0;
    this.scene.add(ground);
    const grid = new THREE.GridHelper(20, 20, 0x365e2c, 0x487f38);
    grid.position.y = ground.position.y + 0.01;
    this.scene.add(grid);

    const targetShaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.04, 0.04, 1.7, 8),
      new THREE.MeshBasicMaterial({ color: 0xffd54f, depthTest: false }),
    );
    targetShaft.position.y = 0.85;
    targetShaft.renderOrder = 10;
    this.targetArrow.add(targetShaft);
    // The target is a visual annotation, including when it points through the ground.
    for (const part of [this.targetArrow.line, this.targetArrow.cone]) {
      const materials = Array.isArray(part.material) ? part.material : [part.material];
      materials.forEach((material) => { material.depthTest = false; });
      part.renderOrder = 10;
    }

    this.buildVehicle();
    this.scene.add(this.vehicle, this.targetArrow);
    this.observer = new ResizeObserver(() => this.resize());
    this.observer.observe(container);
    this.resize();
    this.unsubscribe = [
      telemetry.onRecord((record) => this.accept(record)),
      telemetry.onGeneration(() => this.reset()),
      telemetry.onConnection((connected) => {
        if (!connected) {
          this.reset();
        }
      }),
    ];
    for (const message of [
      "ATTITUDE_QUATERNION", "LOCAL_POSITION_NED", "ATTITUDE_TARGET", "RPM", "SERVO_OUTPUT_RAW",
    ]) {
      const record = telemetry.get(message);
      if (record) {
        this.accept(record);
      }
      const rotor = telemetry.get("NAMED_VALUE_FLOAT", "rx", "SIM_RPM");
      if (rotor) this.motion.accept(rotor, performance.now());
    }
    document.addEventListener("visibilitychange", this.onVisibilityChange);
    this.animate();
  }

  configureSwash(parameters: ReadonlyMap<string, ParameterResult>): void {
    try {
      this.motion.configureSwash(parameters);
      this.swashError = null;
    } catch (error) {
      this.reportSwashError(error);
    }
    this.dirty = true;
  }

  private accept(record: MessageRecord): void {
    try {
      this.motion.accept(record, performance.now());
    } catch (error) {
      this.reportSwashError(error);
    }
  }

  private reportSwashError(error: unknown): void {
    const message = `Blade pitch unavailable: ${error instanceof Error ? error.message : String(error)}`;
    if (this.swashError !== message) this.reportError(message);
    this.swashError = message;
  }

  get hasCaptureTarget(): boolean {
    return this.motion.targetVisible;
  }

  get targetDirectionError(): TargetDirectionError | null {
    return this.motion.targetDirectionError();
  }

  dispose(): void {
    cancelAnimationFrame(this.animation);
    this.observer.disconnect();
    document.removeEventListener("visibilitychange", this.onVisibilityChange);
    for (const unsubscribe of this.unsubscribe) {
      unsubscribe();
    }
    const geometries = new Set<THREE.BufferGeometry>();
    const materials = new Set<THREE.Material>();
    this.scene.traverse((object) => {
      if (object instanceof THREE.Mesh || object instanceof THREE.Line) {
        geometries.add(object.geometry);
        if (Array.isArray(object.material)) {
          object.material.forEach((material) => materials.add(material));
        } else {
          materials.add(object.material);
        }
      }
    });
    geometries.forEach((geometry) => geometry.dispose());
    materials.forEach((material) => material.dispose());
    this.airframe.textures.forEach((texture) => texture.dispose());
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }

  private buildVehicle(): void {
    this.airframe.root.add(this.bladeTrails.group);
    this.vehicle.add(this.airframe.root);
  }

  private reset(): void {
    this.motion.reset();
    this.dirty = this.bladeTrails.clear() || this.dirty;
    this.swashError = null;
  }

  private onVisibilityChange = (): void => {
    cancelAnimationFrame(this.animation);
    this.dirty = this.bladeTrails.clear() || this.dirty;
    if (!document.hidden) {
      this.previousFrame = performance.now();
      this.animate();
    }
  };

  private resize(): void {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  private animate = (): void => {
    const now = performance.now();
    const elapsed = Math.min(0.1, (now - this.previousFrame) / 1_000);
    this.previousFrame = now;
    if (this.updateVehicle(elapsed, now) || this.dirty) {
      this.renderer.render(this.scene, this.camera);
      this.dirty = false;
    }
    this.animation = requestAnimationFrame(this.animate);
  };

  private updateVehicle(elapsed: number, now: number): boolean {
    this.motion.update(elapsed, now);
    let changed = false;
    if (1 - Math.abs(this.vehicle.quaternion.dot(this.motion.attitude)) > 1e-10) {
      this.vehicle.quaternion.copy(this.motion.attitude);
      changed = true;
    }
    const positionChanged = this.vehicle.position.distanceToSquared(this.motion.position) > 1e-10;
    if (positionChanged) {
      this.vehicle.position.copy(this.motion.position);
      changed = true;
    }
    const spinDelta = this.motion.rotorRpm * 2 * Math.PI / 60 * elapsed;
    this.spin = (this.spin + spinDelta) % (2 * Math.PI);
    changed = updateRotorPose(this.airframe, this.spin, this.motion.bladePitch) || changed;
    changed = this.bladeTrails.update(
      this.spin, spinDelta, this.motion.bladePitch, now / 1_000,
    ) || changed;
    if (fitRotorCamera(this.camera, this.airframe.rotor)) {
      changed = true;
    }

    if (this.motion.targetVisible) {
      this.motion.targetArrowPose(this.targetOrigin, this.rotorAxis);
      if (!this.targetArrow.visible
        || this.targetArrow.position.distanceToSquared(this.targetOrigin) > 1e-10
        || this.rotorAxis.distanceToSquared(this.previousRotorAxis) > 1e-10) {
        this.previousRotorAxis.copy(this.rotorAxis);
        this.targetArrow.position.copy(this.targetOrigin);
        this.targetArrow.setDirection(this.rotorAxis);
        changed = true;
      }
    }
    if (this.targetArrow.visible !== this.motion.targetVisible) {
      this.targetArrow.visible = this.motion.targetVisible;
      changed = true;
    }
    return changed;
  }
}

import "./styles.css";
import { createLinkHubApi, sceneOptions } from "./runtime-api";
import { eulerFromAttitudeQuaternion } from "./attitude";
import {
  formatKbps,
  formatLinkHeader,
  messageThroughputRows,
} from "./link-throughput";
import type { LinkHubStatus } from "./types";
import { ExperimentController } from "./experiment";
import { ExperimentButton } from "./experiment-button";
import { CameraPanel } from "./camera-panel";
import { CsvPanel } from "./csv-panel";
import { formatCopterMode } from "./modes";
import { isArmed } from "./mav";
import { PassiveController, type PassivePhase } from "./passive";
import { VehicleScene } from "./scene";
import { BLADE_PITCH_PARAMETERS, swashControlPositions } from "./swashplate";
import { TelemetryStore } from "./telemetry";
import {
  isTelemetryProfile,
  TELEMETRY_PROFILE_OPTIONS,
} from "./telemetry-rates";
import { Terminal } from "./terminal";
import { MOTOR_TO_ROTOR_GEAR_RATIO } from "./vehicle-motion";
import { YawModel } from "./yaw-model";
import { YawPanel } from "./yaw-panel";
import { YawRecorder } from "./yaw-recorder";
import { WobbleModel } from "./wobble-model";
import { WobblePanel } from "./wobble-panel";
import { WobbleRecorder } from "./wobble-recorder";
import { SwashPanel } from "./swash-panel";
import { MotorPanel } from "./motor-panel";
import { PanelDisclosure } from "./panel-disclosure";

function required<T extends Element>(selector: string): T {
  const element = document.querySelector<T>(selector);
  if (!element) {
    throw new Error(`Missing required element ${selector}`);
  }
  return element;
}

const api = createLinkHubApi();
const telemetry = new TelemetryStore(api);
const output = required<HTMLElement>("#terminal-output");
const operationState = required<HTMLElement>("#operation-state");
const connectionState = required<HTMLElement>("#connection-state");
const telemetryProfile = required<HTMLSelectElement>("#telemetry-profile");
const linkThroughput = required<HTMLButtonElement>("#link-throughput");
const linkDetails = required<HTMLElement>("#link-details");
const overlay = required<HTMLElement>("#telemetry-overlay");
const form = required<HTMLFormElement>("#terminal-form");
const input = required<HTMLInputElement>("#terminal-input");
const swashControls = required<HTMLElement>("#swash-controls");
const cyclicDot = required<HTMLElement>("#cyclic-dot");
const collectiveDot = required<HTMLElement>("#collective-dot");
const targetErrorWidget = required<HTMLElement>("#target-error-widget");
const targetErrorDot = required<HTMLElement>("#target-error-dot");
const targetErrorValue = required<HTMLElement>("#target-error-value");

for (const profile of TELEMETRY_PROFILE_OPTIONS) {
  telemetryProfile.add(new Option(profile.label, profile.name));
}
telemetryProfile.value = telemetry.profile;

let terminal: Terminal;
const write = (message: string, kind: "info" | "error" | "fc" = "info") => {
  if (terminal) {
    terminal.write(message, kind);
    return;
  }
  const line = document.createElement("div");
  line.className = `terminal-line ${kind}`;
  line.textContent = message;
  output.append(line);
};
const setPhase = (phase: PassivePhase) => {
  operationState.textContent = phase === "collective" || phase === "swash" ? `${phase} (servos live)` : phase;
  operationState.className = `badge ${phase}`;
};
const passive = new PassiveController(api, telemetry, write, setPhase);
const experiment = new ExperimentController(api, telemetry, passive, write);
terminal = new Terminal(form, input, output, api, telemetry, passive, experiment);
const cameraPanel = new CameraPanel(
  required<HTMLButtonElement>("#camera-button"),
  required<HTMLDialogElement>("#camera-dialog"),
  api,
);
const experimentButton = new ExperimentButton(
  required<HTMLButtonElement>("#experiment-button"),
  required<HTMLDialogElement>("#experiment-dialog"),
  experiment,
  write,
);
const scene = new VehicleScene(
  required<HTMLElement>("#scene"), telemetry, (message) => write(message, "error"), sceneOptions,
);
const csvPanel = new CsvPanel(
  required<HTMLElement>("#csv-panel"),
  api,
  (message) => write(message, "error"),
);

function updateOverlay(): void {
  const status = telemetry.status;
  const attitude = eulerFromAttitudeQuaternion(telemetry.get("ATTITUDE_QUATERNION"));
  const servos = telemetry.get("SERVO_OUTPUT_RAW");
  const rpm = telemetry.get("RPM");
  const physicsRpm = telemetry.get("NAMED_VALUE_FLOAT", "rx", "SIM_RPM")?.fields.value;
  const degrees = (value: unknown) => (
    typeof value === "number" ? (value * 180 / Math.PI).toFixed(1) : "n/a"
  );
  const armed = isArmed(status);
  const motorRpm = typeof rpm?.fields.rpm1 === "number" && rpm.fields.rpm1 >= 0
    ? rpm.fields.rpm1
    : null;
  const rpmText = typeof physicsRpm === "number" && Number.isFinite(physicsRpm) && physicsRpm >= 0
    ? `physics rotor ${physicsRpm.toFixed(1)} RPM · motor RPM unavailable`
    : motorRpm === null
    ? "RPM unavailable"
    : `motor ${motorRpm.toFixed(0)} RPM  rotor ${(motorRpm / MOTOR_TO_ROTOR_GEAR_RATIO).toFixed(1)} RPM`;
  const controls = swashControlPositions(
    Number(servos?.fields.servo1_raw),
    Number(servos?.fields.servo2_raw),
    Number(servos?.fields.servo3_raw),
  );
  if (controls) {
    cyclicDot.style.left = `${(controls.cyclicLeftRight + 1) * 50}%`;
    cyclicDot.style.top = `${(1 - controls.cyclicUpDown) * 50}%`;
    collectiveDot.style.top = `${(1 - controls.collectiveUpDown) * 50}%`;
  }
  const targetError = scene.targetDirectionError;
  targetErrorWidget.classList.toggle("unavailable", targetError === null);
  if (targetError) {
    const limitDegrees = 30;
    const right = Math.max(-1, Math.min(1, targetError.rightDegrees / limitDegrees));
    const forward = Math.max(-1, Math.min(1, targetError.forwardDegrees / limitDegrees));
    targetErrorDot.style.left = `${(right + 1) * 50}%`;
    targetErrorDot.style.top = `${(1 - forward) * 50}%`;
    targetErrorValue.textContent = `${targetError.totalDegrees.toFixed(1)}°`;
  } else {
    targetErrorValue.textContent = "n/a";
  }
  swashControls.classList.toggle(
    "unavailable",
    controls === null && targetError === null,
  );
  overlay.textContent = [
    `${armed ? "ARMED" : "disarmed"} · ${formatCopterMode(status?.custom_mode)}`,
    `roll ${degrees(attitude?.roll)}°  pitch ${degrees(attitude?.pitch)}°  yaw ${degrees(attitude?.yaw)}°`,
    rpmText,
  ].join("\n");
}

let overlayTimer: number | undefined;
function scheduleOverlay(): void {
  if (overlayTimer === undefined) {
    overlayTimer = window.setTimeout(() => {
      overlayTimer = undefined;
      updateOverlay();
    }, 100);
  }
}
function renderLinkThroughput(status: LinkHubStatus | null): void {
  linkThroughput.textContent = formatLinkHeader(
    status, telemetry.get("BATTERY_STATUS")?.fields, telemetry.get("SYS_STATUS")?.fields,
  );
  const rows = messageThroughputRows(status);
  const table = document.createElement("table");
  const head = table.createTHead().insertRow();
  for (const label of ["Message", "RX kbps", "TX kbps"]) {
    head.append(Object.assign(document.createElement("th"), { textContent: label }));
  }
  const body = table.createTBody();
  for (const row of rows) {
    const tr = body.insertRow();
    for (const text of [row.message, formatKbps(row.rxBps), formatKbps(row.txBps)]) {
      tr.insertCell().textContent = text;
    }
  }
  if (rows.length === 0) {
    const empty = document.createElement("div");
    empty.className = "empty";
    empty.textContent = status?.connected ? "No traffic in the last 3 s" : "Not connected";
    linkDetails.replaceChildren(empty);
  } else {
    linkDetails.replaceChildren(table);
  }
}

function setLinkDetailsOpen(open: boolean): void {
  linkDetails.hidden = !open;
  linkThroughput.setAttribute("aria-expanded", String(open));
}
linkThroughput.addEventListener("click", () => setLinkDetailsOpen(linkDetails.hidden));
document.addEventListener("click", (event) => {
  if (!linkDetails.hidden && event.target instanceof Node
    && !linkThroughput.contains(event.target) && !linkDetails.contains(event.target)) {
    setLinkDetailsOpen(false);
  }
});
document.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && !linkDetails.hidden) {
    setLinkDetailsOpen(false);
  }
});
renderLinkThroughput(null);

telemetry.onRecord((record) => {
  if (record.direction === "rx" && (
    record.message === "HEARTBEAT"
    || record.message === "ATTITUDE_QUATERNION"
    || record.message === "ATTITUDE_TARGET"
    || record.message === "SERVO_OUTPUT_RAW"
    || record.message === "RPM"
    || (record.message === "NAMED_VALUE_FLOAT" && record.fields.name === "SIM_RPM")
  )) {
    scheduleOverlay();
  }
});
telemetry.onGeneration(() => {
  renderLinkThroughput(null);
  scheduleOverlay();
  connectionState.textContent = "reconnecting";
  connectionState.className = "badge offline";
});
telemetry.onConnection((connected, error) => {
  if (!connected) {
    renderLinkThroughput(null);
  }
  scheduleOverlay();
  connectionState.textContent = connected ? "connected" : "offline";
  connectionState.className = `badge ${connected ? "online" : "offline"}`;
  if (error) {
    write(`Telemetry connection lost: ${error.message}`, "error");
  } else if (connected) {
    write("Telemetry connection restored.");
  }
});
telemetry.onWarning((message) => write(message, "error"));

const motorPanel = new MotorPanel(required<HTMLElement>("#motor-panel"), api, write, experiment);
const swashPanel = new SwashPanel(
  required<HTMLElement>("#swash-panel"), passive, telemetry, write, () => terminal.compassActive,
);
const yawModel = new YawModel();
const yawPanel = new YawPanel(required<HTMLElement>("#yaw-panel"), yawModel, api, write);
const yawRecorder = new YawRecorder(api, yawModel, (error) => {
  write(`Yaw chart: ${error.message}`, "error");
});
const wobbleModel = new WobbleModel();
const wobblePanel = new WobblePanel(required<HTMLElement>("#wobble-panel"), wobbleModel);
const wobbleRecorder = new WobbleRecorder(api, wobbleModel, (error) => {
  write(`Wobble analyzer: ${error.message}`, "error");
});
telemetry.onGeneration(() => {
  yawModel.reset();
  void configureYawModel();
  void yawPanel.refreshGains();
});
telemetry.onGeneration(() => wobbleModel.reset());
let swashConfigurationEpoch = 0;
telemetry.onGeneration(() => { void configureSceneSwash(); });
telemetry.onConnection((connected) => {
  if (connected) void configureSceneSwash();
  else swashConfigurationEpoch += 1;
});
const disclosures = ([
  ["motor-panel", "Motor"], ["swash-panel", "Swash"], ["yaw-panel", "Yaw"],
  ["wobble-panel", "Wobble"], ["csv-panel", "CSVs"],
] as const).map(([id, title]) => new PanelDisclosure(required<HTMLElement>(`#${id}`), title));

async function configureYawModel(): Promise<void> {
  try {
    const parameters = await api.getParameters(["SERVO9_MIN", "SERVO9_MAX", "RAWES_YAW_SLP"]);
    const minimum = parameters.get("SERVO9_MIN");
    const maximum = parameters.get("SERVO9_MAX");
    const slope = parameters.get("RAWES_YAW_SLP");
    if (!minimum || !maximum || !slope) {
      throw new Error("Yaw configuration response is missing requested parameters");
    }
    yawModel.configure(minimum.value, maximum.value, slope.value);
  } catch (error) {
    write(
      `Yaw chart is using default servo range and yaw gain: ${error instanceof Error ? error.message : String(error)}`,
      "error",
    );
  }
}

async function configureSceneSwash(): Promise<void> {
  const epoch = ++swashConfigurationEpoch;
  try {
    const parameters = await api.getParameters(BLADE_PITCH_PARAMETERS);
    if (epoch === swashConfigurationEpoch) scene.configureSwash(parameters);
  } catch (error) {
    if (epoch !== swashConfigurationEpoch) return;
    write(`Blade pitch unavailable: ${error instanceof Error ? error.message : String(error)}`, "error");
  }
}

telemetry.onStatus((status) => {
  renderLinkThroughput(status);
  telemetryProfile.value = telemetry.profile;
});
telemetryProfile.addEventListener("change", async () => {
  const profile = telemetryProfile.value;
  if (!isTelemetryProfile(profile)) {
    write(`Unknown telemetry profile ${profile}.`, "error");
    telemetryProfile.value = telemetry.profile;
    return;
  }
  telemetryProfile.disabled = true;
  try {
    await telemetry.setProfile(profile);
    write(`Telemetry profile changed to ${profile}.`);
  } catch (error) {
    write(
      `Telemetry profile change failed: ${error instanceof Error ? error.message : String(error)}`,
      "error",
    );
  } finally {
    telemetryProfile.value = telemetry.profile;
    telemetryProfile.disabled = false;
  }
});

while (!telemetry.status) {
  try {
    await telemetry.start();
  } catch (error) {
    connectionState.textContent = "offline";
    connectionState.className = "badge offline";
    write(error instanceof Error ? error.message : String(error), "error");
    await new Promise((resolve) => window.setTimeout(resolve, 1_000));
  }
}
connectionState.textContent = "connected";
connectionState.className = "badge online";
updateOverlay();
await passive.reconcile().catch((error) => {
  write(`Passive reconciliation failed: ${error instanceof Error ? error.message : String(error)}`, "error");
});
motorPanel.open();
swashPanel.open();
void configureYawModel();
void configureSceneSwash();
yawRecorder.start();
yawPanel.open();
wobbleRecorder.start();
wobblePanel.open();

window.addEventListener("beforeunload", () => {
  window.clearTimeout(overlayTimer);
  yawRecorder.stop();
  yawPanel.dispose();
  wobbleRecorder.stop();
  wobblePanel.dispose();
  swashPanel.dispose();
  motorPanel.dispose();
  csvPanel.dispose();
  disclosures.forEach((disclosure) => disclosure.dispose());
  experimentButton.dispose();
  cameraPanel.dispose();
  scene.dispose();
  telemetry.stop();
});

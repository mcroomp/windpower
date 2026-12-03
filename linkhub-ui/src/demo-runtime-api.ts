import { LinkHubApi } from "./api";
import { DemoBackend } from "./demo-backend";
import { SimulatedBackend } from "./demo/simulated-backend";
import recording from "./demo/pumping-cycle.json";
import type { VehicleSceneOptions } from "./scene";

const replay = new URLSearchParams(location.search).has("replay");

export const sceneOptions: VehicleSceneOptions = replay
  ? { followVehicle: true, groundHeight: recording.groundHeight }
  : { followVehicle: true };

export function createLinkHubApi(): LinkHubApi {
  if (!replay) {
    document.title = "RAWES LinkHub / Interactive browser simulator";
    const heading = document.querySelector("h1");
    if (heading) heading.textContent = "Interactive bench simulator";
    const label = document.querySelector(".scene-panel .eyebrow");
    if (label) label.textContent = "RAWES / SYNTHETIC DEMO / NO HARDWARE / NOTHING SAVED";
    const hint = document.querySelector(".control-hint");
    if (hint) hint.textContent = 'Start an experiment, then enter "run passive". Motor connects off automatically; click Start to run it. Focus terminal for keys: arrows roll/pitch; ,/. yaw; -/= thrust.';
    return new LinkHubApi("", new SimulatedBackend().fetch);
  }
  document.title = "RAWES LinkHub / Recorded SITL pumping cycle";
  const backend = new DemoBackend();
  const heading = document.querySelector("h1");
  if (heading) {
    const update = () => {
      const { time, phase } = backend.playback;
      heading.textContent = `${phase} / ${time.toFixed(1)} of ${recording.duration.toFixed(1)} s`;
    };
    update();
    window.setInterval(update, 250);
  }
  const label = document.querySelector(".scene-panel .eyebrow");
  if (label) {
    label.textContent = "RAWES / RECORDED SITL / READ-ONLY";
  }
  return new LinkHubApi("", backend.fetch);
}

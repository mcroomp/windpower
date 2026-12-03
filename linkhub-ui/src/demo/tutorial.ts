const STEPS = [
  {
    title: "What is RAWES?",
    target: null,
    description: `<b>RAWES</b> means <b>Rotary Airborne Wind Energy System</b>:
      a tethered, four-bladed rotor kite designed to harvest wind energy.
      Wind makes the rotor autorotate; no flight motor drives the main rotor.
      As the kite pulls tether out, a winch drives a generator on the ground.
      The tether is then reeled back in at lower energy cost and the cycle repeats.
      <p>The real kit is controlled by <b>ArduPilot in its traditional-helicopter
      configuration</b> (classic helicopter control), with RAWES Lua behavior.
      It controls collective and cyclic through the swashplate, and yaw through
      the instrument bay's counter-rotation motor, rather than flying as a
      multirotor.</p>
      <p>This LinkHub interface is used for bench testing, live telemetry,
      servo/control setup, and documenting experiments with synchronized data
      and camera recordings on the real system.</p>
      <p>Here you are using a <b>synthetic bench demo</b>, not a flying kite.
      An external drive stands in for wind to spin the rotor, while a separate
      yaw compensator controls hub heading. You can learn the operator workflow
      and see how collective/cyclic blade pitch responds. No hardware connects,
      no data is saved, and this is not a flight or energy-performance prediction.</p>`,
  },
  {
    title: "Meet the bench simulator",
    target: null,
    description: `This is a browser-only bench simulation, not connected hardware.
      <ul>
        <li><b>3D view:</b> the rotor, blade pitch, body attitude, and live RPM.</li>
        <li><b>Command panel:</b> create/stop experiments, attach Cameras,
          type commands, and use the keyboard controls.</li>
        <li><b>Motor:</b> start/stop the external rotor drive and set its speed.</li>
        <li><b>Swash:</b> servo readback and disarmed collective/cyclic setup.</li>
        <li><b>Yaw:</b> heading/rate tracking and yaw-controller diagnostics.</li>
        <li><b>Wobble:</b> attitude vibration and frequency analysis.</li>
        <li><b>CSVs:</b> measurement gauges when a CSV feed is available
          (not supplied by this demo).</li>
      </ul>
      <p>The assembly has two distinct parts: the <b>blue rotor hub</b> turns
      with the four blades, while the <b>red checkerboard instrument bay</b>
      carries the flight controller, sensors, and counter-rotation motor.
      That motor counter-rotates the instrument bay relative to the spinning
      hub to keep the bay's orientation steady. The red bay shows measured
      body attitude, not commanded blade pitch. If counter-rotation is off
      or insufficient, the instrument bay can start turning too.</p>
      <p>The <b>yellow arrow</b> shows the commanded upper rotor-axis direction:
      where the controller wants the rotor to point, not its measured direction
      and not the wind. Roll/pitch commands tilt this reference. Compare it with
      the actual rotor axis; the <b>Target Error</b> bullseye shows their tilt
      difference, ignoring rotation about that axis.</p>
      <p>One blade leaves <b>red leading-edge</b> and <b>blue trailing-edge</b>
      tip trails. Collective separates the rings vertically; cyclic makes
      them undulate once per turn. The faint grey ring is the neutral plane.
      Older trail samples fade away.</p>
      Click a panel's name to expand its details. Next, we will attach cameras
      before creating an experiment. Follow the red boxes yourself; the guide
      does not run commands for you.`,
  },
  {
    title: "Attach phone cameras first",
    target: "#camera-button",
    description: `Click <b>Cameras</b> in the red box to see the sample QR code.
      For a real bench session, put each phone on the same network, scan the
      camera QR, accept the local certificate warning, and tap <b>Enable camera</b>
      on the phone. Keep its page in the foreground and check that the camera
      appears ready before starting an experiment; it then records automatically.
      This demo's QR contains an example message only: it cannot pair a phone
      and no video is captured. Close the Cameras dialog, then select Next.`,
  },
  {
    title: "Create an experiment",
    target: "#experiment-button",
    description: `Click <b>Start Experiment</b> in the red box, give the experiment
      a name, and click <b>Start</b> in the dialog. Wait for the snapshot checks
      to finish. This unlocks arming and the external motor controls.
      Everything in this demo stays in browser memory: no hardware is connected
      and no experiment files are saved.`,
  },
  {
    title: "Arm the simulated flight controller",
    target: "#terminal-input",
    description: `Click the red command box, type <code>run passive</code>, and
      press <kbd>Enter</kbd>. The normal command workflow arms the simulated
      vehicle, waits for heli runup, captures a hold target in GUIDED_NOGPS, and
      checks for quiet attitude before enabling passive controls. Wait until the operation badge
      says <b>running</b>. The demo models the controller; it does not run real
      ArduPilot or Lua. Arming does not start the external rotor drive.`,
  },
  {
    title: "Start the external rotor drive",
    target: '#motor-panel [data-role="on"]',
    description: `Click <b>Start</b> in the red box in the Motor panel.
      Leave the speed at its initial 10% for now. This is the external bench
      drive: it spins the rotor, independently of arming. In passive mode the
      separate yaw-compensator model works to hold the hub heading as the rotor
      accelerates. Watch the rotor and motor RPM rise.`,
  },
  {
    title: "Return to the command panel and fly the swash",
    target: "#terminal-input",
    description: `Click the red command box again so it has keyboard focus.
      Use <kbd>=</kbd> (the +/= key, without Shift) to increase collective and
      <kbd>-</kbd> to decrease it. Arrow keys change roll/pitch targets:
      watch the yellow target arrow and cyclic indicator move as the blades
      feather. The bench restrains
      body roll/pitch, so the swash keeps responding instead of the whole
      vehicle tilting. <kbd>,</kbd>/<kbd>.</kbd> adjust yaw.
      When finished, the experiment's <b>Stop</b> button ramps down the drive,
      waits for spin-down, and applies safe-off.`,
  },
] as const;

export class DemoTutorial {
  private index = 0;
  private target: HTMLElement | null = null;
  private readonly guide = document.createElement("section");
  private readonly progress: HTMLElement;
  private readonly title: HTMLElement;
  private readonly description: HTMLElement;
  private readonly next: HTMLButtonElement;
  private readonly position = () => {
    if (!this.target) {
      this.guide.dataset.horizontal = "right";
      this.guide.dataset.vertical = "top";
      this.guide.style.maxHeight = `${Math.max(0, window.innerHeight - 32)}px`;
      return;
    }
    const bounds = this.target.getBoundingClientRect();
    this.guide.dataset.horizontal = bounds.left + bounds.width / 2 > window.innerWidth / 2
      ? "left" : "right";
    const above = bounds.top - 32;
    const below = window.innerHeight - bounds.top - bounds.height - 32;
    this.guide.dataset.vertical = above > below ? "top" : "bottom";
    const beside = Math.max(bounds.left, window.innerWidth - bounds.left - bounds.width)
      >= Math.min(360, window.innerWidth - 32) + 32;
    this.guide.style.maxHeight = `${Math.max(0, beside ? window.innerHeight - 32 : Math.max(above, below))}px`;
  };

  constructor() {
    this.guide.className = "demo-tutorial";
    this.guide.setAttribute("role", "region");
    this.guide.setAttribute("aria-label", "Demo tutorial");
    this.guide.innerHTML = `
      <div aria-live="polite">
        <p data-role="progress" class="eyebrow"></p>
        <h2 data-role="title"></h2>
        <div data-role="description" class="demo-tutorial-description"></div>
      </div>
      <p class="demo-tutorial-hint">Use the red-boxed control yourself, then select Next.
        This guide never starts or stops the simulation for you.</p>
      <div class="demo-tutorial-actions">
        <button data-role="skip" type="button">Skip tutorial</button>
        <button data-role="next" type="button">Next</button>
      </div>`;
    const element = <T extends HTMLElement>(role: string): T => {
      const found = this.guide.querySelector<T>(`[data-role="${role}"]`);
      if (!found) throw new Error(`Missing demo tutorial element ${role}`);
      return found;
    };
    this.progress = element("progress");
    this.title = element("title");
    this.description = element("description");
    this.next = element("next");
    this.next.addEventListener("click", () => {
      this.index += 1;
      if (this.index === STEPS.length) this.close();
      else this.render();
    });
    element("skip").addEventListener("click", () => this.close());
    document.body.append(this.guide);
    window.addEventListener("resize", this.position);
    document.addEventListener("scroll", this.position, true);
    this.render();
  }

  private render(): void {
    const step = STEPS[this.index]!;
    const target = step.target === null ? null : document.querySelector<HTMLElement>(step.target);
    if (step.target !== null && !target) throw new Error(`Missing demo tutorial target ${step.target}`);
    this.target?.removeAttribute("data-demo-tutorial-target");
    this.target = target;
    target?.setAttribute("data-demo-tutorial-target", "");
    this.progress.textContent = `Demo guide / ${this.index + 1} of ${STEPS.length}`;
    this.title.textContent = step.title;
    this.description.innerHTML = step.description;
    this.next.textContent = this.index === STEPS.length - 1 ? "Finish" : "Next";
    target?.scrollIntoView({ block: "nearest", inline: "nearest" });
    this.position();
    (target ?? this.next).focus({ preventScroll: true });
  }

  private close(): void {
    this.target?.removeAttribute("data-demo-tutorial-target");
    this.target = null;
    window.removeEventListener("resize", this.position);
    document.removeEventListener("scroll", this.position, true);
    this.guide.remove();
    document.querySelector<HTMLInputElement>("#terminal-input")?.focus({ preventScroll: true });
  }
}

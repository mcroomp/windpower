/** Changes presentation only; acquisition and control ownership stay with the panel. */
export class PanelDisclosure {
  private readonly button: HTMLButtonElement;
  private readonly details: HTMLElement;
  private expanded = false;

  constructor(private readonly root: HTMLElement, private readonly title: string) {
    this.details = document.createElement("div");
    this.details.id = `${root.id}-details`;
    this.details.className = "panel-details";
    this.details.append(...root.childNodes);
    const summary = this.details.querySelector<HTMLElement>("[data-panel-summary]");
    if (!summary) throw new Error(`Missing compact summary for ${root.id}`);
    const row = document.createElement("div");
    row.className = "panel-summary";
    this.button = document.createElement("button");
    this.button.type = "button";
    this.button.className = "panel-disclosure";
    this.button.textContent = title;
    this.button.setAttribute("aria-controls", this.details.id);
    this.button.addEventListener("click", this.toggle);
    row.append(this.button, summary);
    root.classList.add("collapsible-panel");
    root.replaceChildren(row, this.details);
    this.render();
  }

  dispose(): void {
    this.button.removeEventListener("click", this.toggle);
  }

  private readonly toggle = (): void => {
    this.expanded = !this.expanded;
    this.render();
  };

  private render(): void {
    this.details.hidden = !this.expanded;
    this.root.classList.toggle("panel-expanded", this.expanded);
    this.button.setAttribute("aria-expanded", String(this.expanded));
    this.button.setAttribute("aria-label", `${this.expanded ? "Collapse" : "Expand"} ${this.title} panel`);
  }
}

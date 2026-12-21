import type { LinkHubApi } from "./api";
import { recordingProblem, RECORDING_STALLED_MS } from "./camera-recording";
import type { CameraPhone, CameraStatus, CameraVideo } from "./types";

const POLL_MS = 1_500;

function describeVideo(video: CameraVideo, nowMs: number): string {
  const size = `${(video.bytes / 1e6).toFixed(1)} MB in ${video.chunks} chunks`;
  if (video.finished) return `${video.file}: ${size}, finished`;
  const idle = nowMs - video.updated_at_ns / 1e6;
  return `${video.file}: ${size}, ${idle > RECORDING_STALLED_MS ? `no data for ${Math.round(idle / 1_000)} s` : "recording"}`;
}

function describePhone(phone: CameraPhone, camera: CameraStatus): string {
  const status = camera.experiment_id
    ? recordingProblem(phone, camera) ?? `${phone.label}: recording verified`
    : `${phone.label}: ready`;
  const capture = phone.capture;
  const resolution = capture?.width && capture.height ? `${capture.width} × ${capture.height}` : "resolution unavailable";
  const frameRate = capture?.frame_rate ? `${Number(capture.frame_rate.toFixed(2))} fps` : "frame rate unavailable";
  const bitrate = capture?.video_bits_per_second != null
    ? `${capture.video_bits_per_second.toLocaleString()} bits per second (encoder target)` : "bitrate unavailable";
  const mimeType = capture?.mime_type;
  const codec = mimeType?.match(/(?:^|;)\s*codecs\s*=\s*"?([^";]+)/i)?.[1];
  const encoding = mimeType
    ? `${mimeType.split(";")[0]} · codec: ${codec ?? "not reported by browser"}` : "codec unavailable";
  return `${status} · ${resolution} · ${frameRate} · ${bitrate} · ${encoding}`;
}

function listItems(lines: string[], empty: string): HTMLLIElement[] {
  return (lines.length ? lines : [empty]).map((line) => {
    const item = document.createElement("li");
    item.textContent = line;
    return item;
  });
}

/**
 * Header button and dialog for phone cameras. Phones connect once by scanning
 * the QR code and then record every experiment automatically; the button
 * shows how many are connected.
 */
export class CameraPanel {
  private readonly poll: ReturnType<typeof setInterval>;
  private readonly qr: HTMLElement;
  private readonly link: HTMLAnchorElement;
  private readonly reason: HTMLElement;
  private readonly phones: HTMLUListElement;
  private readonly videos: HTMLUListElement;
  private readonly preview: HTMLElement;
  private readonly previewLabel: HTMLElement;
  private readonly previewImage: HTMLImageElement;
  private readonly previewStatus: HTMLElement;
  private previewStream: string | null = null;
  private previewInFlight = false;
  private statusInFlight = false;
  private phonesKey = "";
  private qrSvg: string | null = null;

  constructor(
    private readonly button: HTMLButtonElement,
    private readonly dialog: HTMLDialogElement,
    private readonly api: Pick<LinkHubApi, "cameraStatus" | "cameraPreview">,
  ) {
    this.qr = this.element("#camera-qr");
    this.link = this.element("#camera-url");
    this.reason = this.element("#camera-reason");
    this.phones = this.element("#camera-phones");
    this.videos = this.element("#camera-videos");
    this.preview = this.element("#camera-preview");
    this.previewLabel = this.element("#camera-preview-label");
    this.previewImage = this.element("#camera-preview-image");
    this.previewStatus = this.element("#camera-preview-status");
    this.previewImage.addEventListener("error", () => {
      this.previewImage.hidden = true;
      this.previewStatus.textContent = "Preview image could not be displayed.";
    });
    this.element<HTMLButtonElement>("#camera-preview-close").addEventListener("click", () => this.closePreview());
    dialog.addEventListener("close", () => this.closePreview());
    this.element<HTMLButtonElement>("#camera-close").addEventListener("click", () => dialog.close());
    button.addEventListener("click", () => {
      if (!dialog.open) dialog.showModal();
      void this.refresh();
    });
    this.poll = setInterval(() => void this.refresh(), POLL_MS);
    void this.refresh();
  }

  dispose(): void {
    clearInterval(this.poll);
    this.closePreview();
  }

  private closePreview(): void {
    this.previewStream = null;
    this.preview.hidden = true;
    this.previewImage.removeAttribute("src");
  }

  private async refreshPreview(): Promise<void> {
    const stream = this.previewStream;
    if (!stream || !this.dialog.open || this.previewInFlight) return;
    this.previewInFlight = true;
    try {
      const { image } = await this.api.cameraPreview(stream);
      if (this.previewStream !== stream) return;
      this.previewImage.hidden = image === null;
      if (image) this.previewImage.src = image;
      this.previewStatus.textContent = image
        ? "Preview refreshes about every 1.5 seconds."
        : "Waiting for a preview frame. Keep the phone camera page in the foreground.";
    } catch (error) {
      if (this.previewStream !== stream) return;
      this.previewImage.hidden = true;
      this.previewStatus.textContent = `Preview unavailable: ${error instanceof Error ? error.message : String(error)}`;
    } finally {
      this.previewInFlight = false;
    }
  }

  private async refresh(): Promise<void> {
    if (this.statusInFlight) return;
    this.statusInFlight = true;
    let camera: CameraStatus;
    try {
      camera = await this.api.cameraStatus();
    } catch (error) {
      this.button.textContent = "📷 Cameras ?";
      this.button.classList.toggle("recording", false);
      this.reason.hidden = false;
      this.reason.textContent = `Camera status unavailable: ${error instanceof Error ? error.message : String(error)}`;
      if (this.previewStream) {
        this.previewImage.hidden = true;
        this.previewStatus.textContent = this.reason.textContent;
      }
      return;
    } finally {
      this.statusInFlight = false;
    }
    const recording = camera.experiment_id
      ? camera.phones.filter((phone) => recordingProblem(phone, camera) === null)
      : [];
    const count = camera.phones.length + Number(camera.gopro.enabled);
    const verifiedCount = recording.length + Number(camera.gopro.enabled && camera.gopro.state === "recording");
    const verified = camera.experiment_id && count > 0
      ? ` · ${verifiedCount}/${count} verified`
      : "";
    const gopro = camera.gopro.enabled
      ? `GoPro (${camera.gopro.model ?? "required camera"}): ${camera.gopro.state}${camera.gopro.error ? ` — ${camera.gopro.error}` : ""}` : null;
    this.button.textContent = `📷 ${count} camera${count === 1 ? "" : "s"}${verified}`;
    this.button.classList.toggle("recording", !!camera.experiment_id && count > 0 && verifiedCount === count);
    this.button.title = [gopro, ...camera.phones.map((phone) => describePhone(phone, camera))]
      .filter(Boolean).join("\n") || "No phone camera connected; click to show the QR code";
    if (!this.dialog.open) return;

    if (camera.qr_svg !== this.qrSvg) {
      this.qrSvg = camera.qr_svg;
      if (camera.qr_svg) this.qr.innerHTML = camera.qr_svg;
      else this.qr.replaceChildren();
    }
    this.qr.hidden = !camera.qr_svg;
    this.link.hidden = !camera.url;
    if (camera.url) {
      this.link.href = camera.url;
      this.link.textContent = camera.url;
    }
    this.reason.hidden = !camera.reason;
    this.reason.textContent = camera.reason ?? "";
    const phonesKey = JSON.stringify([gopro, camera.phones.map((phone) => [phone.stream, describePhone(phone, camera)])]);
    if (phonesKey !== this.phonesKey) {
      this.phonesKey = phonesKey;
      this.phones.replaceChildren(...(camera.phones.length ? camera.phones.map((phone) => {
        const item = document.createElement("li");
        const button = document.createElement("button");
        button.type = "button";
        button.className = "camera-phone";
        button.textContent = describePhone(phone, camera);
        button.title = "Show camera preview";
        button.addEventListener("click", () => {
          this.previewStream = phone.stream;
          this.previewLabel.textContent = phone.label;
          this.preview.hidden = false;
          this.previewImage.hidden = true;
          this.previewImage.removeAttribute("src");
          this.previewStatus.textContent = "Loading preview...";
          void this.refreshPreview();
        });
        item.replaceChildren(button);
        return item;
      }) : listItems([], "No phone connected.")), ...(gopro ? listItems([gopro], "") : []));
    }
    if (this.previewStream && !camera.phones.some((phone) => phone.stream === this.previewStream)) {
      this.previewStream = null;
      this.previewImage.hidden = true;
      this.previewImage.removeAttribute("src");
      this.previewStatus.textContent = "Camera disconnected.";
    }
    void this.refreshPreview();
    const now = camera.now_ns / 1e6;
    this.videos.hidden = camera.experiment_id === null;
    this.videos.replaceChildren(...listItems(
      camera.videos.map((video) => describeVideo(video, now)),
      "No recording received for this experiment yet.",
    ));
  }

  private element<T extends Element = HTMLElement>(selector: string): T {
    const found = this.dialog.querySelector<T>(selector);
    if (!found) throw new Error(`Missing camera element ${selector}`);
    return found;
  }
}

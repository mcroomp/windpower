import { niceStep } from "./chart-scale";
import { CSV_INPUTS, type CsvInput, type CsvPoint } from "./csv-model";

const COLORS = ["#78b7ff", "#f0c36b", "#71ddb4", "#c792ea"];
export function csvAxisRange(values: readonly number[]): { min: number; max: number; ticks: number[] } {
  if (!values.length || values.some((value) => !Number.isFinite(value))) {
    throw new RangeError("CSV scaling requires finite samples");
  }
  const magnitudes = values.map(Math.abs).sort((a, b) => a - b);
  const percentile = magnitudes[Math.ceil(magnitudes.length * 0.95) - 1]!;
  const limit = percentile === 0 ? 1 : percentile;
  if (!Number.isFinite(limit * 2)) throw new RangeError("CSV magnitudes exceed the chart range");
  const step = niceStep(limit * 2, 4);
  const last = Math.floor(limit / step);
  return {
    min: -limit, max: limit,
    ticks: Array.from({ length: last * 2 + 1 }, (_, index) => (index - last) * step),
  };
}

function axisLabel(value: number): string {
  const magnitude = Math.abs(value);
  return magnitude >= 1e6 || (magnitude > 0 && magnitude < 0.001)
    ? value.toExponential(2) : Number(value.toPrecision(4)).toString();
}

export function drawCsvChart(
  canvas: HTMLCanvasElement, groups: readonly CsvPoint[][], input: CsvInput,
  zeroed: boolean, emptyMessage: string,
): void {
  const color = COLORS[CSV_INPUTS.indexOf(input)]!;
  const lines = [
    { label: `${input} ${zeroed ? "zeroed" : "raw"}`, color, smooth: false },
    { label: `${input} 1 s mean`, color, smooth: true },
  ];
  const width = Math.max(320, canvas.clientWidth);
  const height = 240;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.font = "10px ui-monospace, 'Cascadia Code', monospace";
  ctx.textAlign = "left";
  let legendX = 56, legendY = 15;
  for (const line of lines) {
    const itemWidth = 21 + ctx.measureText(line.label).width + 18;
    if (legendX > 56 && legendX + itemWidth > width - 10) {
      legendX = 56;
      legendY += 20;
    }
    ctx.strokeStyle = line.color;
    ctx.lineWidth = line.smooth ? 2 : 1;
    ctx.setLineDash(line.smooth ? [5, 3] : []);
    ctx.beginPath(); ctx.moveTo(legendX, legendY - 3); ctx.lineTo(legendX + 15, legendY - 3); ctx.stroke();
    ctx.fillStyle = line.color;
    ctx.fillText(line.label, legendX + 21, legendY);
    legendX += itemWidth;
  }
  const top = legendY + 32;
  ctx.setLineDash([]);
  const points = groups.flat();
  let t0 = Infinity, t1 = -Infinity;
  const readings: number[] = [];
  const means: number[] = [];
  for (const point of points) {
    t0 = Math.min(t0, point.time);
    t1 = Math.max(t1, point.time);
    if (point[input] !== null) readings.push(point[input]);
    if (point.means[input] !== null) means.push(point.means[input]);
  }
  const values = readings.length ? readings : means;
  ctx.fillStyle = "#8fa2bc";
  if (!values.length) {
    ctx.fillText(emptyMessage, 56, top + 30);
    return;
  }
  const range = csvAxisRange(values);
  const { min, max } = range;
  const clipped = values.filter((value) => Math.abs(value) > max).length;
  ctx.fillText(`P95: ±${axisLabel(max)} | ${clipped} clipped`, 56, top - 12);
  const span = Math.max(t1 - t0, 0.001);
  const left = 56, plotWidth = width - 66, plotHeight = height - top - 40;
  const x = (time: number) => left + (time - t0) / span * plotWidth;
  const y = (value: number) => top + (max - value) / (max - min) * plotHeight;
  for (const tick of range.ticks) {
    const py = y(tick);
    ctx.strokeStyle = "rgba(70, 90, 121, 0.35)";
    ctx.beginPath(); ctx.moveTo(left, py); ctx.lineTo(width - 10, py); ctx.stroke();
    ctx.textAlign = "right";
    ctx.fillText(axisLabel(tick), left - 6, py + 3);
  }
  for (let tick = 0; tick <= 4; tick++) {
    const fraction = tick / 4;
    ctx.textAlign = tick === 0 ? "left" : tick === 4 ? "right" : "center";
    ctx.fillText(((t1 - t0) * fraction).toFixed(2), left + fraction * plotWidth, height - 23);
  }
  ctx.textAlign = "center";
  ctx.fillText(`Estimated acquisition elapsed (s) · ${zeroed ? "zeroed" : "raw"} ADC counts`, left + plotWidth / 2, height - 6);
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, plotWidth, plotHeight);
  ctx.clip();
  for (const line of lines) {
    ctx.strokeStyle = line.color;
    ctx.fillStyle = line.color;
    ctx.lineWidth = line.smooth ? 2 : 1;
    ctx.setLineDash(line.smooth ? [5, 3] : []);
    for (const group of groups) {
      ctx.beginPath();
      let connected = false;
      for (const point of group) {
        const value = line.smooth ? point.means[input] : point[input];
        if (value === null) {
          if (line.smooth) connected = false;
          continue;
        }
        if (value < min || value > max) {
          ctx.fillRect(x(point.time) - 2, value > max ? top : top + plotHeight - 4, 4, 4);
          connected = false;
          continue;
        }
        if (connected) ctx.lineTo(x(point.time), y(value));
        else ctx.moveTo(x(point.time), y(value));
        connected = true;
        ctx.fillRect(x(point.time) - 1, y(value) - 1, 2, 2);
      }
      ctx.stroke();
    }
  }
  ctx.restore();
  ctx.setLineDash([]);
}

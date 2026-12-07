// The map: grid, driven trail, planned path, waypoints and the rover. Used small on Drive, large on Autonomy.
import { el } from "./dom";

export interface Point { x: number; y: number } // m, x east, y north

export function mapView() {
  const canvas = el("canvas", { class: "map", role: "img", "aria-label": "Map of the rover and its waypoints" });
  const trail: Point[] = [];
  const scale = 20; // px per m
  let centre: Point = { x: 0, y: 0 };

  function draw(rover: (Point & { yaw: number }) | undefined, waypoints: Point[] = []) {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (!w || !h) return;
    const ratio = devicePixelRatio;
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
    }
    const g = canvas.getContext("2d")!;
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, w, h);
    if (rover) {
      centre = { x: rover.x, y: rover.y };
      const last = trail.at(-1);
      if (!last || Math.hypot(last.x - rover.x, last.y - rover.y) > 0.1) trail.push({ x: rover.x, y: rover.y });
      if (trail.length > 2000) trail.shift();
    }
    const px = (p: Point): [number, number] => [w / 2 + (p.x - centre.x) * scale, h / 2 - (p.y - centre.y) * scale];
    const line = (points: Point[], colour: string, width: number, dash: number[] = []) => {
      g.beginPath();
      points.forEach((p, i) => (i ? g.lineTo(...px(p)) : g.moveTo(...px(p))));
      g.strokeStyle = colour;
      g.lineWidth = width;
      g.setLineDash(dash);
      g.stroke();
      g.setLineDash([]);
    };
    const step = 5; // m between grid lines
    const half = { x: w / 2 / scale, y: h / 2 / scale };
    for (let x = Math.ceil((centre.x - half.x) / step) * step; x <= centre.x + half.x; x += step)
      line([{ x, y: centre.y - half.y }, { x, y: centre.y + half.y }], "#262b31", 1);
    for (let y = Math.ceil((centre.y - half.y) / step) * step; y <= centre.y + half.y; y += step)
      line([{ x: centre.x - half.x, y }, { x: centre.x + half.x, y }], "#262b31", 1);
    line(trail, "#6b737d", 2);
    if (rover && waypoints.length) line([rover, ...waypoints], "#f06cf0", 2, [8, 6]);
    waypoints.forEach((p, i) => {
      g.beginPath();
      g.arc(...px(p), 11, 0, 2 * Math.PI);
      g.fillStyle = "#0a0c0e";
      g.fill();
      g.strokeStyle = "#f06cf0";
      g.stroke();
      g.fillStyle = "#fff";
      g.font = "12px sans-serif";
      g.textAlign = "center";
      g.textBaseline = "middle";
      g.fillText(String(i + 1), ...px(p));
    });
    if (rover) {
      g.save();
      g.translate(...px(rover));
      g.rotate(-rover.yaw);
      g.beginPath();
      g.moveTo(12, 0);
      g.lineTo(-9, 8);
      g.lineTo(-4, 0);
      g.lineTo(-9, -8);
      g.closePath();
      g.fillStyle = "#fff";
      g.fill();
      g.restore();
    }
    g.fillStyle = "#fff";
    g.fillRect(12, h - 14, step * scale, 2);
    g.font = "11px sans-serif";
    g.textAlign = "left";
    g.fillText(`${step} m`, 18 + step * scale, h - 13);
  }

  /** Pixel of a click to metres. */
  function toWorld(event: MouseEvent): Point {
    const box = canvas.getBoundingClientRect();
    return {
      x: centre.x + (event.clientX - box.left - box.width / 2) / scale,
      y: centre.y - (event.clientY - box.top - box.height / 2) / scale,
    };
  }

  return { root: canvas, draw, toWorld };
}

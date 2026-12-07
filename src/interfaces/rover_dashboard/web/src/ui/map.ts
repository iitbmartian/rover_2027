// The map: what navigation has mapped, grid, driven trail, planned path, waypoints and the rover. Used small on
// Drive, large on Autonomy. The mouse wheel zooms.
import type { Layer, Point, Pose } from "../data/navigation";
import type { OccupancyGrid } from "../data/types";
import { el } from "./dom";

export type { Point };

export interface Overlay {
  /** The positions are on navigation's map, not wheel odometry: the two do not share an origin. */
  mapped: boolean;
  grid?: OccupancyGrid;
  globalCost?: Layer;
  localCost?: Layer;
  path?: Point[];
  goal?: Point;
  waypoints?: Point[];
}

type Colour = (value: number) => [number, number, number, number];
const MAPPED: Colour = (value) => {
  const shade = 46 + Math.round((value / 100) * 190); // free is dark, an obstacle nearly white
  return [shade, shade + 4, shade + 10, 255];
};
// cost 0 is clear, higher is more solid; 99 and 100 are where the rover's centre must not go
const cost = (r: number, g: number, b: number): Colour => (value) =>
  [r, g, b, value === 0 ? 0 : value >= 99 ? 220 : 40 + Math.round(value * 1.2)];
const GLOBAL = cost(80, 135, 255);
const LOCAL = cost(255, 140, 40);

/** One pixel per cell, north at the top. Unknown cells are left clear. */
function picture({ info: { width, height }, data }: OccupancyGrid, colour: Colour): HTMLCanvasElement {
  const canvas = el("canvas");
  canvas.width = width;
  canvas.height = height;
  const image = new ImageData(width, height);
  for (let row = 0; row < height; row++) {
    for (let column = 0; column < width; column++) {
      const value = data[row * width + column];
      if (value < 0) continue;
      const at = ((height - 1 - row) * width + column) * 4;
      image.data.set(colour(value), at);
    }
  }
  canvas.getContext("2d")!.putImageData(image, 0, 0);
  return canvas;
}

export function mapView() {
  const canvas = el("canvas", { class: "map", role: "img", "aria-label": "Map of the rover and its waypoints" });
  const trail: Point[] = [];
  let scale = 20; // px per m
  let centre: Point = { x: 0, y: 0 };
  const pictures = new WeakMap<OccupancyGrid, HTMLCanvasElement>();
  let wasMapped = false;
  canvas.addEventListener("wheel", (event) => {
    event.preventDefault();
    scale = Math.min(100, Math.max(4, scale * (event.deltaY < 0 ? 1.2 : 1 / 1.2)));
  }, { passive: false });

  function draw(rover: Pose | undefined, { mapped, grid, globalCost, localCost, path, goal, waypoints = [] }: Overlay) {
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
    if (mapped !== wasMapped) trail.length = 0;
    wasMapped = mapped;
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
    // `origin` is the grid's south west corner
    const paint = (cells: OccupancyGrid, origin: Pose, colour: Colour) => {
      if (!pictures.has(cells)) pictures.set(cells, picture(cells, colour));
      const { resolution, width, height } = cells.info;
      g.save();
      g.imageSmoothingEnabled = false;
      g.translate(...px(origin));
      g.rotate(-origin.yaw);
      g.drawImage(pictures.get(cells)!, 0, -height * resolution * scale, width * resolution * scale,
        height * resolution * scale);
      g.restore();
    };
    if (mapped) {
      // the map is not turned (RTAB-Map's never is)
      if (grid) paint(grid, { ...grid.info.origin.position, yaw: 0 }, MAPPED);
      if (globalCost) paint(globalCost.grid, globalCost.origin, GLOBAL);
      if (localCost) paint(localCost.grid, localCost.origin, LOCAL);
    }
    const step = 5; // m between grid lines
    const half = { x: w / 2 / scale, y: h / 2 / scale };
    for (let x = Math.ceil((centre.x - half.x) / step) * step; x <= centre.x + half.x; x += step)
      line([{ x, y: centre.y - half.y }, { x, y: centre.y + half.y }], "#262b31", 1);
    for (let y = Math.ceil((centre.y - half.y) / step) * step; y <= centre.y + half.y; y += step)
      line([{ x: centre.x - half.x, y }, { x: centre.x + half.x, y }], "#262b31", 1);
    line(trail, "#6b737d", 2);
    if (path?.length) line(path, "#f06cf0", 3);
    if (rover && waypoints.length) line([rover, ...waypoints], "#f06cf0", 1, [8, 6]);
    if (goal) {
      g.beginPath();
      g.arc(...px(goal), 9, 0, 2 * Math.PI);
      g.strokeStyle = "#35d6f5";
      g.lineWidth = 3;
      g.stroke();
      g.lineWidth = 1;
    }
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

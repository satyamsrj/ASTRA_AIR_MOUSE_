import { memo, useCallback, useEffect, useRef, useState } from 'react';
import { Crosshair, Layers, LocateFixed, Maximize, Minus, Plus, RotateCw } from 'lucide-react';
import type { OccupancyGrid, TrajectoryPoint, Survivor } from '@/types';
import type { ArenaGrid } from '@/store';

// ─── Map renderer ─────────────────────────────────────────────

// Crisp Daylight Studio default vs optional RViz high-contrast mode.
const CELL_COLORS_STUDIO = {
  unknown:    '#E2E8F0',
  free:       '#FFFFFF',
  occupied:   '#334155',
  explored:   '#F8FAFC',
  frontier:   '#D97706',
  drone:      '#0D9488',
  trajectory: 'rgba(13, 148, 136, 0.35)',
  survivor:   '#059669',
  start:      '#64748B',
  waypoint:   '#0D9488',
};

const CELL_COLORS_RVIZ = {
  unknown:    '#808080',
  free:       '#FFFFFF',
  occupied:   '#000000',
  explored:   '#E0E0E0',
  frontier:   '#FFD27A',
  drone:      '#0D9488',
  trajectory: 'rgba(13, 148, 136, 0.55)',
  survivor:   '#059669',
  start:      '#D97706',
  waypoint:   '#0D9488',
};

// ─── Build a demo procedural map ─────────────────────────────

export function buildDemoMap(): OccupancyGrid {
  const W = 80, H = 80;
  const data = new Array(W * H).fill(-1); // all unknown initially

  // Carve free corridors
  const carve = (x0: number, y0: number, x1: number, y1: number) => {
    const dx = Math.sign(x1 - x0), dy = Math.sign(y1 - y0);
    let x = x0, y = y0;
    while (x !== x1 || y !== y1) {
      for (let ox = -1; ox <= 1; ox++)
        for (let oy = -1; oy <= 1; oy++) {
          const nx = x + ox, ny = y + oy;
          if (nx >= 0 && nx < W && ny >= 0 && ny < H)
            data[ny * W + nx] = 0;
        }
      if (x !== x1) x += dx;
      else y += dy;
    }
  };

  // Main corridors
  carve(40, 40, 40, 10); carve(40, 10, 60, 10); carve(60, 10, 60, 30);
  carve(40, 40, 20, 40); carve(20, 40, 20, 20); carve(20, 20, 50, 20);
  carve(40, 40, 40, 65); carve(40, 65, 60, 65); carve(60, 65, 60, 50);
  carve(40, 40, 15, 40); carve(15, 40, 15, 60); carve(15, 60, 35, 60);
  carve(50, 20, 50, 40); carve(30, 20, 30, 35);

  // Rooms
  const fillRoom = (cx: number, cy: number, rw: number, rh: number) => {
    for (let x = cx - rw; x <= cx + rw; x++)
      for (let y = cy - rh; y <= cy + rh; y++)
        if (x >= 0 && x < W && y >= 0 && y < H)
          data[y * W + x] = 0;
  };
  fillRoom(60, 10, 5, 5); fillRoom(20, 20, 5, 5);
  fillRoom(60, 65, 5, 5); fillRoom(15, 55, 5, 5);
  fillRoom(50, 32, 4, 4);

  // Mark explored region (near origin)
  for (let i = 0; i < W * H; i++) {
    if (data[i] === 0) {
      const x = i % W, y = Math.floor(i / W);
      const dist = Math.sqrt((x - 40) ** 2 + (y - 40) ** 2);
      if (dist < 18) data[i] = 50; // explored marker
    }
  }

  // Frontier cells (edges of explored)
  for (let i = 0; i < W * H; i++) {
    if (data[i] === 0) {
      const x = i % W, y = Math.floor(i / W);
      const dist = Math.sqrt((x - 40) ** 2 + (y - 40) ** 2);
      if (dist >= 16 && dist < 20) data[i] = 75; // frontier
    }
  }

  // Walls
  for (let i = 0; i < W * H; i++) {
    if (data[i] === -1) {
      const x = i % W, y = Math.floor(i / W);
      let hasNeighborFree = false;
      for (const [dx, dy] of [[-1,0],[1,0],[0,-1],[0,1]]) {
        const nx = x + dx, ny = y + dy;
        if (nx >= 0 && nx < W && ny >= 0 && ny < H && data[ny * W + nx] >= 0)
          hasNeighborFree = true;
      }
      if (hasNeighborFree) data[i] = 100; // wall
    }
  }

  return {
    meta: { width: W, height: H, resolution: 0.2, originX: -8, originY: -8 },
    data,
    timestamp: Date.now(),
  };
}

// ─── Component ────────────────────────────────────────────────

/** The drone's next waypoint, arena `world` frame (backend `next_waypoint`). */
export interface MapWaypoint {
  x: number;
  y: number;
  source?: string;
}

export interface PlannedWaypointPin {
  id: number;
  x: number;
  y: number;
  z?: number;
}

export interface MapCoordEvent {
  x: number;
  y: number;
  cellLabel?: string;
  screenX: number;
  screenY: number;
}

interface OccupancyGridMapProps {
  map: OccupancyGrid | null;
  droneX: number | null;
  droneY: number | null;
  droneYaw: number | null;
  trajectory: TrajectoryPoint[];
  survivors: Survivor[];
  /** Competition grid (A1..): drawn over the map, survivor grid boxes highlighted. */
  grid?: ArenaGrid | null;
  /** Entry/exit marker position (world frame) and label. */
  startPoint?: { x: number; y: number };
  startLabel?: string;
  /** Next waypoint (world frame): marker, line from the drone and distance label. */
  nextWaypoint?: MapWaypoint | null;
  /** User-placed local planned waypoints / custom origin shown on the Fly / Plan canvas. */
  plannedWaypoints?: PlannedWaypointPin[];
  customOrigin?: { x: number; y: number } | null;
  onCursorMove?: (coords: { x: number; y: number; cellLabel?: string } | null) => void;
  onMapClick?: (coords: MapCoordEvent) => void;
  onClearTrail?: () => void;
  compactControls?: boolean;
  toolbarTopClass?: string;
  /** Text under "NO DRONE DATA" while there is no map. */
  emptyHint?: string;
  className?: string;
}

// Survivor hotspot: radius of the heat area drawn around a tagged survivor, metres. The
// detector's 0.75 m association radius plus its measured localisation error (~0.5 m median).
const HOTSPOT_RADIUS_M = 1.0;

const MONO = 'JetBrains Mono, monospace';
const ZOOM_MIN = 0.5;
const ZOOM_MAX = 14;
const PREFS_KEY = 'nidar_map_view_v2';

function cellLabel(gx: number, gy: number) {
  // Same convention as nidar_map2d/grid_visualizer.py: row letter from y (south to north),
  // column number from x (west to east).
  return `${String.fromCharCode(65 + gy)}${gx + 1}`;
}

// ─── View state ───────────────────────────────────────────────

interface Layers {
  grid: boolean;       // competition grid boxes A1..
  survivors: boolean;  // survivors and hotspots
  trail: boolean;      // flown path
  waypoint: boolean;   // next waypoint, line and label
  frontier: boolean;   // frontier cells (only present if the bridge marks them)
  axes: boolean;       // world axes at the origin
}

interface ViewPrefs {
  layers: Layers;
  rot: number;         // view rotation in quarter turns, clockwise: 0 = north up (today's view)
  mirror: boolean;     // mirror left-right (applied before rotation)
  follow: boolean;     // keep the drone centred
  palette: 'studio' | 'rviz';
}

const DEFAULT_PREFS: ViewPrefs = {
  layers: { grid: true, survivors: true, trail: true, waypoint: true, frontier: true, axes: true },
  rot: 0, mirror: false, follow: false, palette: 'studio',
};

function loadPrefs(): ViewPrefs {
  try {
    const raw = window.localStorage.getItem(PREFS_KEY);
    if (!raw) return DEFAULT_PREFS;
    const p = JSON.parse(raw) as Partial<ViewPrefs>;
    return {
      layers: { ...DEFAULT_PREFS.layers, ...(p.layers ?? {}) },
      rot: typeof p.rot === 'number' ? ((Math.round(p.rot) % 4) + 4) % 4 : 0,
      mirror: !!p.mirror,
      follow: !!p.follow,
      palette: p.palette === 'rviz' ? 'rviz' : 'studio',
    };
  } catch {
    return DEFAULT_PREFS;
  }
}

const LAYER_LABELS: [keyof Layers, string][] = [
  ['grid', 'Grid boxes'], ['survivors', 'Survivors / hotspots'], ['trail', 'Flight trail'],
  ['waypoint', 'Next waypoint'], ['frontier', 'Frontier'], ['axes', 'World axes'],
];

function getPalette(mode: 'studio' | 'rviz') {
  return mode === 'rviz' ? CELL_COLORS_RVIZ : CELL_COLORS_STUDIO;
}

/** One ImageData pixel per map cell, rows flipped so north (+Y) is up, built once per map
 *  update. It is drawn scaled with smoothing off, so zoom and pan never touch the cells again
 *  (a 0.05 m arena map has ~118k cells). */
function buildCellLayer(map: OccupancyGrid, showFrontier: boolean, paletteMode: 'studio' | 'rviz'): HTMLCanvasElement {
  const { width: mW, height: mH } = map.meta;
  const off = document.createElement('canvas');
  off.width = mW;
  off.height = mH;
  const octx = off.getContext('2d');
  if (!octx) return off;
  const img = octx.createImageData(mW, mH);
  const px = new Uint32Array(img.data.buffer);
  const little = new Uint8Array(new Uint32Array([1]).buffer)[0] === 1;
  const pack = (r: number, g: number, b: number) =>
    little ? (255 << 24) | (b << 16) | (g << 8) | r : (r << 24) | (g << 16) | (b << 8) | 255;
  const isRviz = paletteMode === 'rviz';
  const cUnknown = isRviz ? pack(0x80, 0x80, 0x80) : pack(0xe2, 0xe8, 0xf0);
  const cWall = isRviz ? pack(0, 0, 0) : pack(0x33, 0x41, 0x55);
  const cFree = isRviz ? pack(255, 255, 255) : pack(255, 255, 255);
  const cExplored = isRviz ? pack(0xe0, 0xe0, 0xe0) : pack(0xf8, 0xfa, 0xfc);
  const cFrontier = isRviz ? pack(0xff, 0xd2, 0x7a) : pack(0xfd, 0xe6, 0x8a);
  const data = map.data;
  for (let y = 0; y < mH; y++) {
    const dst = (mH - 1 - y) * mW;
    const src = y * mW;
    for (let x = 0; x < mW; x++) {
      const v = data[src + x];
      px[dst + x] = v === -1 ? cUnknown : v === 100 ? cWall : v === 75 ? (showFrontier ? cFrontier : cFree)
        : v === 50 ? cExplored : cFree;
    }
  }
  octx.putImageData(img, 0, 0);
  return off;
}

const niceLength = (m: number) => {
  const p = Math.pow(10, Math.floor(Math.log10(m)));
  const f = m / p;
  return (f >= 5 ? 5 : f >= 2 ? 2 : 1) * p;
};

function OccupancyGridMapImpl({
  map, droneX, droneY, droneYaw, trajectory, survivors, grid = null,
  startPoint = { x: 0, y: 0 }, startLabel = 'START', nextWaypoint = null,
  plannedWaypoints = [], customOrigin = null, onCursorMove, onMapClick, onClearTrail,
  compactControls = false, toolbarTopClass = 'top-3 right-3',
  emptyHint = 'FAST-LIO2 local occupancy grid offline. Awaiting telemetry or ROS/MAVLink link.',
  className = '',
}: OccupancyGridMapProps) {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const [prefs, setPrefs] = useState<ViewPrefs>(loadPrefs);
  const [zoomPct, setZoomPct] = useState(100);
  const [layersOpen, setLayersOpen] = useState(false);
  const [legendOpen, setLegendOpen] = useState(!compactControls);

  // Everything the draw loop reads lives in refs: the loop is set up once per map presence and
  // never re-created by the 10 Hz telemetry re-renders, which only mark the view dirty.
  const propsRef = useRef({
    map, droneX, droneY, droneYaw, trajectory, survivors, grid, startPoint, startLabel, nextWaypoint,
    plannedWaypoints, customOrigin, onCursorMove, onMapClick,
  });
  propsRef.current = {
    map, droneX, droneY, droneYaw, trajectory, survivors, grid, startPoint, startLabel, nextWaypoint,
    plannedWaypoints, customOrigin, onCursorMove, onMapClick,
  };
  const prefsRef = useRef(prefs);
  prefsRef.current = prefs;
  const view = useRef({ zoom: 1, panX: 0, panY: 0 });
  const dirty = useRef(true);
  dirty.current = true;
  const hasMap = !!map;

  useEffect(() => {
    try { window.localStorage.setItem(PREFS_KEY, JSON.stringify(prefs)); } catch { /* private mode */ }
  }, [prefs]);

  const setZoom = useCallback((z: number, anchor?: { x: number; y: number }) => {
    const v = view.current;
    const nz = Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, z));
    const cv = canvasRef.current;
    if (cv) {
      const C = { x: cv.clientWidth / 2, y: cv.clientHeight / 2 };
      const a = prefsRef.current.follow || !anchor ? C : anchor;
      const k = nz / v.zoom;
      v.panX = a.x - C.x - k * (a.x - C.x - v.panX);
      v.panY = a.y - C.y - k * (a.y - C.y - v.panY);
    }
    v.zoom = nz;
    setZoomPct(Math.round(nz * 100));
    dirty.current = true;
  }, []);

  const resetView = useCallback(() => {
    view.current = { zoom: 1, panX: 0, panY: 0 };
    setZoomPct(100);
    setPrefs(p => ({ ...p, rot: 0, mirror: false, follow: false }));
    dirty.current = true;
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    const wrap = wrapRef.current;
    if (!canvas || !wrap || !hasMap) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    let raf = 0;
    let layer: { src: OccupancyGrid; frontier: boolean; palette: 'studio' | 'rviz'; canvas: HTMLCanvasElement } | null = null;
    let lastAnim = 0;

    const resize = () => {
      const dpr = window.devicePixelRatio || 1;
      const w = Math.max(1, Math.round(wrap.clientWidth * dpr));
      const h = Math.max(1, Math.round(wrap.clientHeight * dpr));
      // Assigning canvas.width clears it even when unchanged: only on a real change.
      if (canvas.width !== w) canvas.width = w;
      if (canvas.height !== h) canvas.height = h;
      dirty.current = true;
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(wrap);

    const screenToWorld = (clientX: number, clientY: number) => {
      const P = propsRef.current;
      const pf = prefsRef.current;
      const m = P.map;
      if (!m) return null;
      const rect = canvas.getBoundingClientRect();
      const cx = clientX - rect.left;
      const cy = clientY - rect.top;
      const W = rect.width;
      const H = rect.height;
      const mW = m.meta.width;
      const mH = m.meta.height;
      const pad = 20;
      const scale = Math.min((W - pad * 2) / mW, (H - pad * 2) / mH);
      if (scale <= 0) return null;
      const offX = (W - mW * scale) / 2;
      const offY = (H - mH * scale) / 2;
      const v = view.current;
      const ang = (pf.rot * Math.PI) / 2;
      const c = Math.round(Math.cos(ang));
      const s = Math.round(Math.sin(ang));
      const mir = pf.mirror ? -1 : 1;
      const a = v.zoom * c * mir;
      const b = v.zoom * s * mir;
      const c2 = -v.zoom * s;
      const d = v.zoom * c;
      const det = a * d - b * c2;
      if (!det) return null;
      const Cx = W / 2;
      const Cy = H / 2;
      const tx = cx - Cx - v.panX;
      const ty = cy - Cy - v.panY;
      const qx = Cx + (d * tx - c2 * ty) / det;
      const qy = Cy + (-b * tx + a * ty) / det;
      const wx = m.meta.originX + ((qx - offX) / scale) * m.meta.resolution;
      const wy = m.meta.originY + (mH - (qy - offY) / scale) * m.meta.resolution;
      let label: string | undefined;
      if (P.grid) {
        const g = P.grid;
        const gx = Math.floor((wx - g.originX) / g.cellSize);
        const gy = Math.floor((wy - g.originY) / g.cellSize);
        if (gx >= 0 && gy >= 0 && gx < g.cellsX && gy < g.cellsY) {
          label = cellLabel(gx, gy);
        }
      }
      return { x: wx, y: wy, cellLabel: label, screenX: cx, screenY: cy };
    };

    // ── Pointer: drag = pan (turns follow off), wheel = zoom at the cursor, double click = reset
    let drag: { id: number; x: number; y: number; downX: number; downY: number } | null = null;
    const onDown = (e: PointerEvent) => {
      if (e.button !== 0) return;
      drag = { id: e.pointerId, x: e.clientX, y: e.clientY, downX: e.clientX, downY: e.clientY };
      canvas.setPointerCapture(e.pointerId);
      canvas.style.cursor = 'grabbing';
    };
    const onMove = (e: PointerEvent) => {
      const world = screenToWorld(e.clientX, e.clientY);
      propsRef.current.onCursorMove?.(world ? { x: world.x, y: world.y, cellLabel: world.cellLabel } : null);
      if (!drag || drag.id !== e.pointerId) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      drag.x = e.clientX; drag.y = e.clientY;
      if (prefsRef.current.follow && (dx || dy)) setPrefs(p => ({ ...p, follow: false }));
      view.current.panX += dx;
      view.current.panY += dy;
      dirty.current = true;
    };
    const onUp = (e: PointerEvent) => {
      if (drag && drag.id === e.pointerId) {
        const dist = Math.hypot(e.clientX - drag.downX, e.clientY - drag.downY);
        drag = null;
        canvas.style.cursor = 'crosshair';
        if (dist < 5) {
          const world = screenToWorld(e.clientX, e.clientY);
          if (world) propsRef.current.onMapClick?.(world);
        }
      }
    };
    const onLeave = () => propsRef.current.onCursorMove?.(null);
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const r = canvas.getBoundingClientRect();
      setZoom(view.current.zoom * Math.exp(-e.deltaY * 0.0015), { x: e.clientX - r.left, y: e.clientY - r.top });
    };
    canvas.style.cursor = 'crosshair';
    canvas.addEventListener('pointerdown', onDown);
    canvas.addEventListener('pointermove', onMove);
    canvas.addEventListener('pointerup', onUp);
    canvas.addEventListener('pointercancel', onUp);
    canvas.addEventListener('pointerleave', onLeave);
    canvas.addEventListener('wheel', onWheel, { passive: false });
    canvas.addEventListener('dblclick', resetView);

    const draw = (ts: number) => {
      const P = propsRef.current;
      const pf = prefsRef.current;
      const m = P.map;
      if (!m) return;
      const dpr = window.devicePixelRatio || 1;
      const W = canvas.width / dpr, H = canvas.height / dpr;
      const { meta } = m;
      const mW = meta.width, mH = meta.height;
      const v = view.current;

      // Base fit: exactly the previous layout (map centred, 20 px padding, north up).
      const pad = 20;
      const scale = Math.min((W - pad * 2) / mW, (H - pad * 2) / mH);
      const offX = (W - mW * scale) / 2;
      const offY = (H - mH * scale) / 2;
      const base = (wx: number, wy: number) => ({
        x: offX + (wx - meta.originX) / meta.resolution * scale,
        y: offY + (mH - (wy - meta.originY) / meta.resolution) * scale,
      });

      // View transform about the canvas centre: mirror, rotate (quarter turns), zoom, pan.
      const ang = pf.rot * Math.PI / 2;
      const c = Math.round(Math.cos(ang)), s = Math.round(Math.sin(ang));
      const mir = pf.mirror ? -1 : 1;
      const a = v.zoom * c * mir, b = v.zoom * s * mir, c2 = -v.zoom * s, d = v.zoom * c;
      const Cx = W / 2, Cy = H / 2;
      const lin = (px: number, py: number) => ({ x: a * px + c2 * py, y: b * px + d * py });

      if (pf.follow && P.droneX !== null && P.droneY !== null) {
        const q = base(P.droneX, P.droneY);
        const t = lin(q.x - Cx, q.y - Cy);
        const dx = -t.x - v.panX, dy = -t.y - v.panY;
        v.panX += dx * 0.4; v.panY += dy * 0.4;
        if (Math.abs(dx) + Math.abs(dy) > 0.5) dirty.current = true;
      }
      const tf = (wx: number, wy: number) => {
        const q = base(wx, wy);
        const t = lin(q.x - Cx, q.y - Cy);
        return { cx: Cx + v.panX + t.x, cy: Cy + v.panY + t.y };
      };
      const dirVec = (vx: number, vy: number) => lin(vx, -vy);   // world direction -> screen

      const pal = getPalette(pf.palette);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = pf.palette === 'rviz' ? '#E5E7EB' : '#F4F6F8';
      ctx.fillRect(0, 0, W, H);

      // ── Cells ── (cached per map update; zoom, pan and rotation only change the transform)
      if (!layer || layer.src !== m || layer.frontier !== pf.layers.frontier || layer.palette !== pf.palette) {
        layer = { src: m, frontier: pf.layers.frontier, palette: pf.palette, canvas: buildCellLayer(m, pf.layers.frontier, pf.palette) };
      }
      const e = Cx + v.panX - (a * Cx + c2 * Cy), f = Cy + v.panY - (b * Cx + d * Cy);
      ctx.save();
      ctx.setTransform(dpr * a, dpr * b, dpr * c2, dpr * d, dpr * e, dpr * f);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(layer.canvas, offX, offY, mW * scale, mH * scale);
      ctx.restore();

      const pxPerM = scale / meta.resolution * v.zoom;
      ctx.textBaseline = 'alphabetic';

      // ── Competition grid (A1..) ── survivor grid boxes highlighted
      if (pf.layers.grid && P.grid) {
        const g = P.grid;
        const tagged = new Set<string>();
        P.survivors.forEach(sv => {
          if (sv.position.x === null || sv.position.y === null) return;
          const gx = Math.floor((sv.position.x - g.originX) / g.cellSize);
          const gy = Math.floor((sv.position.y - g.originY) / g.cellSize);
          if (gx >= 0 && gy >= 0 && gx < g.cellsX && gy < g.cellsY) tagged.add(cellLabel(gx, gy));
        });
        const fs = Math.max(8, Math.min(12, 8 * Math.sqrt(v.zoom)));
        for (let gy = 0; gy < g.cellsY; gy++) {
          for (let gx = 0; gx < g.cellsX; gx++) {
            const label = cellLabel(gx, gy);
            const p1 = tf(g.originX + gx * g.cellSize, g.originY + (gy + 1) * g.cellSize);
            const p2 = tf(g.originX + (gx + 1) * g.cellSize, g.originY + gy * g.cellSize);
            const x0 = Math.min(p1.cx, p2.cx), y0 = Math.min(p1.cy, p2.cy);
            const w = Math.abs(p2.cx - p1.cx), h = Math.abs(p2.cy - p1.cy);
            if (x0 > W || y0 > H || x0 + w < 0 || y0 + h < 0) continue;
            const isTagged = tagged.has(label);
            if (isTagged) {
              ctx.fillStyle = 'rgba(5,150,105,0.10)';
              ctx.fillRect(x0, y0, w, h);
              ctx.strokeStyle = '#059669';
              ctx.lineWidth = 1.5;
              ctx.setLineDash([4, 3]);
            } else {
              ctx.strokeStyle = '#CBD5E1';
              ctx.lineWidth = 0.8;
            }
            ctx.strokeRect(x0, y0, w, h);
            ctx.setLineDash([]);
            ctx.font = `${isTagged ? 'bold ' : ''}${fs}px ${MONO}`;
            ctx.fillStyle = isTagged ? '#059669' : '#64748B';
            ctx.textAlign = 'left';
            ctx.fillText(label, x0 + 3, y0 + fs + 2);
          }
        }
      }

      // ── Trajectory ──
      if (pf.layers.trail && P.trajectory.length > 1) {
        ctx.beginPath();
        P.trajectory.forEach((pt, i) => {
          const { cx, cy } = tf(pt.x, pt.y);
          if (i === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        });
        ctx.strokeStyle = pal.trajectory;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // ── Planned local waypoints ──
      if (P.plannedWaypoints.length > 0) {
        ctx.beginPath();
        P.plannedWaypoints.forEach((wp, idx) => {
          const { cx, cy } = tf(wp.x, wp.y);
          if (idx === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        });
        ctx.strokeStyle = 'rgba(45, 212, 191, 0.7)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
        P.plannedWaypoints.forEach((wp, idx) => {
          const { cx, cy } = tf(wp.x, wp.y);
          ctx.beginPath();
          ctx.arc(cx, cy, 6, 0, Math.PI * 2);
          ctx.fillStyle = '#2DD4BF';
          ctx.fill();
          ctx.strokeStyle = '#090D12';
          ctx.lineWidth = 1.2;
          ctx.stroke();
          ctx.font = `bold 9px ${MONO}`;
          ctx.fillStyle = '#2DD4BF';
          ctx.textAlign = 'center';
          ctx.fillText(`W${idx + 1}`, cx, cy - 9);
        });
      }

      // ── Survivors ── (hotspot area, then the marker)
      if (pf.layers.survivors) {
        P.survivors.forEach(surv => {
          if (surv.position.x === null || surv.position.y === null) return;
          const { cx, cy } = tf(surv.position.x, surv.position.y);
          const pulse = 0.7 + 0.3 * Math.sin(ts * 0.0035 + surv.id);
          const r = HOTSPOT_RADIUS_M * pxPerM;
          const heat = ctx.createRadialGradient(cx, cy, 0, cx, cy, r);
          heat.addColorStop(0, `rgba(239,68,68,${0.48 * pulse})`);
          heat.addColorStop(0.45, `rgba(245,158,11,${0.26 * pulse})`);
          heat.addColorStop(1, 'rgba(245,158,11,0)');
          ctx.beginPath();
          ctx.arc(cx, cy, r, 0, Math.PI * 2);
          ctx.fillStyle = heat;
          ctx.fill();
          ctx.beginPath();
          ctx.arc(cx, cy, 8 * pulse, 0, Math.PI * 2);
          ctx.fillStyle = `rgba(52,211,153,${0.16 * pulse})`;
          ctx.fill();
          ctx.beginPath();
          ctx.arc(cx, cy, 5, 0, Math.PI * 2);
          ctx.fillStyle = pal.survivor;
          ctx.fill();
          ctx.strokeStyle = 'rgba(0,0,0,0.6)';
          ctx.lineWidth = 1;
          ctx.stroke();
          ctx.font = `bold 9px ${MONO}`;
          ctx.fillStyle = pal.survivor;
          ctx.textAlign = 'center';
          ctx.fillText(surv.gridLabel ? `S${surv.id} · ${surv.gridLabel}` : `S${surv.id}`, cx, cy - 10);
        });
      }

      // ── Origin / Start/Exit marker ──
      {
        const org = P.customOrigin ?? P.startPoint;
        const { cx, cy } = tf(org.x, org.y);
        const pulse = 0.6 + 0.4 * Math.sin(ts * 0.003);
        ctx.beginPath();
        ctx.arc(cx, cy, 9 * pulse, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(148,163,184,${0.14 * pulse})`;
        ctx.fill();
        ctx.beginPath();
        ctx.arc(cx, cy, 4.5, 0, Math.PI * 2);
        ctx.fillStyle = pal.start;
        ctx.fill();
        ctx.font = `8px ${MONO}`;
        ctx.fillStyle = pal.start;
        ctx.textAlign = 'center';
        ctx.fillText(P.customOrigin ? 'SET ORIGIN' : P.startLabel, cx, cy - 11);
      }

      // ── Next waypoint ── ring + diamond, thin line from the drone, label with distance
      const wp = P.nextWaypoint;
      if (pf.layers.waypoint && wp && Number.isFinite(wp.x) && Number.isFinite(wp.y)) {
        const w = tf(wp.x, wp.y);
        const col = pal.waypoint;
        if (P.droneX !== null && P.droneY !== null) {
          const dp = tf(P.droneX, P.droneY);
          ctx.beginPath();
          ctx.moveTo(dp.cx, dp.cy);
          ctx.lineTo(w.cx, w.cy);
          ctx.strokeStyle = 'rgba(45,212,191,0.85)';
          ctx.lineWidth = 1.2;
          ctx.stroke();
        }
        const pulse = 0.5 + 0.5 * Math.sin(ts * 0.005);
        ctx.beginPath();
        ctx.arc(w.cx, w.cy, 9 + 4 * pulse, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(45,212,191,${0.55 - 0.3 * pulse})`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(w.cx, w.cy - 7); ctx.lineTo(w.cx + 7, w.cy); ctx.lineTo(w.cx, w.cy + 7); ctx.lineTo(w.cx - 7, w.cy);
        ctx.closePath();
        ctx.fillStyle = col;
        ctx.fill();
        ctx.strokeStyle = '#090D12';
        ctx.lineWidth = 1.25;
        ctx.stroke();
        const dist = P.droneX !== null && P.droneY !== null ? Math.hypot(wp.x - P.droneX, wp.y - P.droneY) : null;
        const text = dist === null ? 'WP' : `WP ${dist.toFixed(1)} m`;
        ctx.font = `bold 10px ${MONO}`;
        const tw = ctx.measureText(text).width;
        const lx = Math.min(Math.max(w.cx + 12, 4), W - tw - 12), ly = Math.min(Math.max(w.cy - 12, 14), H - 8);
        ctx.fillStyle = 'rgba(9,13,18,0.86)';
        ctx.fillRect(lx - 3, ly - 11, tw + 6, 14);
        ctx.strokeStyle = 'rgba(45,212,191,0.7)';
        ctx.lineWidth = 0.75;
        ctx.strokeRect(lx - 3 + 0.5, ly - 11 + 0.5, tw + 5, 13);
        ctx.fillStyle = col;
        ctx.textAlign = 'left';
        ctx.fillText(text, lx, ly);
      }

      // ── Drone ── (only drawn if telemetry coordinates exist)
      if (P.droneX !== null && P.droneY !== null) {
        const hv = dirVec(Math.cos(P.droneYaw ?? 0), Math.sin(P.droneYaw ?? 0));
        const yaw = Math.atan2(hv.y, hv.x);
        const { cx, cy } = tf(P.droneX, P.droneY);
        const armL = Math.max(8, scale * 0.6);
        const angles = [yaw, yaw + Math.PI, yaw + Math.PI / 2, yaw - Math.PI / 2];

        // Heading FOV Cone (Alpine Teal)
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.arc(cx, cy, Math.max(26, armL * 2.5), yaw - 0.38, yaw + 0.38);
        ctx.closePath();
        ctx.fillStyle = 'rgba(13, 148, 136, 0.14)';
        ctx.fill();

        angles.forEach(an => {
          ctx.beginPath();
          ctx.moveTo(cx, cy);
          ctx.lineTo(cx + Math.cos(an) * armL, cy + Math.sin(an) * armL);
          ctx.strokeStyle = pal.drone;
          ctx.lineWidth = 2;
          ctx.stroke();
        });
        angles.forEach(an => {
          ctx.beginPath();
          ctx.arc(cx + Math.cos(an) * armL, cy + Math.sin(an) * armL, armL * 0.35, 0, Math.PI * 2);
          ctx.strokeStyle = 'rgba(13,148,136,0.55)';
          ctx.lineWidth = 1.5;
          ctx.stroke();
        });
        ctx.beginPath();
        ctx.arc(cx, cy, 4, 0, Math.PI * 2);
        ctx.fillStyle = pal.drone;
        ctx.fill();
        ctx.beginPath();
        ctx.moveTo(cx + Math.cos(yaw) * 14, cy + Math.sin(yaw) * 14);
        ctx.lineTo(cx + Math.cos(yaw + 2.6) * 8, cy + Math.sin(yaw + 2.6) * 8);
        ctx.lineTo(cx + Math.cos(yaw - 2.6) * 8, cy + Math.sin(yaw - 2.6) * 8);
        ctx.closePath();
        ctx.fillStyle = pal.drone;
        ctx.fill();
      }

      // ── World axes ──
      if (pf.layers.axes) {
        const org = tf(0, 0), xe = tf(1.5, 0), ye = tf(0, 1.5);
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(org.cx, org.cy); ctx.lineTo(xe.cx, xe.cy);
        ctx.strokeStyle = '#DC2626'; ctx.stroke();
        ctx.beginPath(); ctx.moveTo(org.cx, org.cy); ctx.lineTo(ye.cx, ye.cy);
        ctx.strokeStyle = '#059669'; ctx.stroke();
        ctx.font = `8px ${MONO}`;
        ctx.textAlign = 'left';
        ctx.fillStyle = '#DC2626'; ctx.fillText('+X', xe.cx + 2, xe.cy + 4);
        ctx.fillStyle = '#059669'; ctx.fillText('+Y', ye.cx + 2, ye.cy + 4);
      }

      // ── Scale bar (bottom-left) ──
      {
        const meters = niceLength(80 / pxPerM);
        const barPx = meters * pxPerM;
        const bx = 14, by = H - 16;
        ctx.beginPath();
        ctx.moveTo(bx, by - 3); ctx.lineTo(bx, by); ctx.lineTo(bx + barPx, by); ctx.lineTo(bx + barPx, by - 3);
        ctx.strokeStyle = '#475569'; ctx.lineWidth = 1.5; ctx.stroke();
        ctx.font = `9px ${MONO}`;
        ctx.fillStyle = '#0F172A'; ctx.textAlign = 'left';
        ctx.fillText(`${meters} m`, bx + barPx + 5, by);
      }

      // ── North arrow (below the toolbar, top-right) ──
      {
        const n = dirVec(0, 1);
        const len = Math.hypot(n.x, n.y) || 1;
        const ux = n.x / len, uy = n.y / len;
        const nx0 = W - 26, ny0 = 112, r = 13;
        ctx.beginPath();
        ctx.arc(nx0, ny0, r + 3, 0, Math.PI * 2);
        ctx.fillStyle = '#FFFFFF';
        ctx.fill();
        ctx.strokeStyle = '#CBD5E1';
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(nx0 + ux * r, ny0 + uy * r);
        ctx.lineTo(nx0 - ux * r * 0.55 - uy * 5, ny0 - uy * r * 0.55 + ux * 5);
        ctx.lineTo(nx0 - ux * r * 0.2, ny0 - uy * r * 0.2);
        ctx.lineTo(nx0 - ux * r * 0.55 + uy * 5, ny0 - uy * r * 0.55 - ux * 5);
        ctx.closePath();
        ctx.fillStyle = '#DC2626';
        ctx.fill();
        ctx.font = `bold 9px ${MONO}`;
        ctx.fillStyle = '#0F172A';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText('N', nx0 + ux * (r + 10), ny0 + uy * (r + 10));
        ctx.textBaseline = 'alphabetic';
      }
    };

    const loop = (ts: number) => {
      raf = requestAnimationFrame(loop);
      const P = propsRef.current;
      // Pulses (survivors, waypoint, start marker) run at ~15 fps; everything else only when
      // something changed (telemetry, map, interaction).
      const animate = ts - lastAnim > 66;
      if (!dirty.current && !animate) return;
      if (document.hidden) return;
      dirty.current = false;
      if (animate) lastAnim = ts;
      if (P.map) draw(ts);
    };
    raf = requestAnimationFrame(loop);

    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
      canvas.removeEventListener('pointerdown', onDown);
      canvas.removeEventListener('pointermove', onMove);
      canvas.removeEventListener('pointerup', onUp);
      canvas.removeEventListener('pointercancel', onUp);
      canvas.removeEventListener('pointerleave', onLeave);
      canvas.removeEventListener('wheel', onWheel);
      canvas.removeEventListener('dblclick', resetView);
    };
  }, [hasMap, setZoom, resetView]);

  const [hoverCell, setHoverCell] = useState<{ label: string; x: number; y: number } | null>(null);

  if (!map) {
    const g = grid ?? { originX: -7.0, originY: -7.0, cellSize: 2.0, cellsX: 7, cellsY: 7 };
    const cols = Array.from({ length: g.cellsX }, (_, i) => i);
    const rows = Array.from({ length: g.cellsY }, (_, i) => g.cellsY - 1 - i); // top = north

    return (
      <div
        className={`relative flex flex-col items-center justify-center h-full w-full select-none p-6 ${className}`}
        style={{
          background: '#F4F6F8',
          backgroundImage: `
            linear-gradient(#CBD5E1 1px, transparent 1px),
            linear-gradient(90deg, #CBD5E1 1px, transparent 1px)
          `,
          backgroundSize: '32px 32px',
        }}
      >
        {/* Interactive Daylight Studio Arena Blueprint Grid */}
        <div
          className="relative w-full max-w-[520px] aspect-square flex flex-col rounded-lg overflow-hidden border"
          style={{ borderColor: '#E2E8F0', background: '#FFFFFF', boxShadow: '0 1px 3px rgba(15, 23, 42, 0.06)' }}
        >
          <div className="flex items-center justify-between px-3 py-1.5 border-b text-[9px] font-mono tracking-widest uppercase" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
            <span className="text-[#475569] font-semibold">LOCAL NED ARENA ({g.cellsX}×{g.cellsY} · {g.cellSize}M)</span>
            <span className="font-semibold" style={{ color: '#D97706' }}>AWAITING /MAP_2D</span>
          </div>

          <div
            className="flex-1 grid gap-1 p-2.5"
            style={{
              gridTemplateColumns: `repeat(${g.cellsX}, minmax(0, 1fr))`,
              background: '#F4F6F8',
            }}
            onMouseLeave={() => {
              setHoverCell(null);
              onCursorMove?.(null);
            }}
          >
            {rows.map((gy) =>
              cols.map((gx) => {
                const label = cellLabel(gx, gy);
                const cx = g.originX + (gx + 0.5) * g.cellSize;
                const cy = g.originY + (gy + 0.5) * g.cellSize;
                const originPt = customOrigin ?? startPoint;
                const isEntry = originPt
                  && Math.abs(originPt.x - cx) <= g.cellSize * 0.65
                  && Math.abs(originPt.y - cy) <= g.cellSize * 0.65;
                const isHovered = hoverCell?.label === label;
                const hasDrone = droneX !== null && droneY !== null
                  && Math.abs(droneX - cx) <= g.cellSize * 0.5
                  && Math.abs(droneY - cy) <= g.cellSize * 0.5;
                const hasSurv = survivors.some(
                  (s) => s.position.x !== null && s.position.y !== null
                    && Math.abs(s.position.x - cx) <= g.cellSize * 0.5
                    && Math.abs(s.position.y - cy) <= g.cellSize * 0.5
                );
                const wpIdx = plannedWaypoints.findIndex(
                  (w) => Math.abs(w.x - cx) <= g.cellSize * 0.5 && Math.abs(w.y - cy) <= g.cellSize * 0.5
                );

                return (
                  <button
                    key={label}
                    type="button"
                    onMouseEnter={() => {
                      setHoverCell({ label, x: cx, y: cy });
                      onCursorMove?.({ x: cx, y: cy, cellLabel: label });
                    }}
                    onClick={(e) => {
                      const r = wrapRef.current?.getBoundingClientRect();
                      onMapClick?.({
                        x: cx,
                        y: cy,
                        cellLabel: label,
                        screenX: r ? e.clientX - r.left : e.clientX,
                        screenY: r ? e.clientY - r.top : e.clientY,
                      });
                    }}
                    className="relative flex flex-col items-center justify-center rounded text-[9px] font-mono transition-all cursor-crosshair"
                    style={{
                      background: isHovered
                        ? 'rgba(13, 148, 136, 0.12)'
                        : wpIdx >= 0
                        ? 'rgba(13, 148, 136, 0.10)'
                        : hasSurv
                        ? 'rgba(5, 150, 105, 0.12)'
                        : isEntry
                        ? '#EEF2F6'
                        : '#FFFFFF',
                      border: isHovered || hasDrone || wpIdx >= 0
                        ? '1px solid #0D9488'
                        : hasSurv
                        ? '1px solid #059669'
                        : isEntry
                        ? '1px solid #94A3B8'
                        : '1px solid #CBD5E1',
                      color: isHovered || wpIdx >= 0 || hasDrone ? '#0D9488' : isEntry ? '#0F172A' : '#64748B',
                      fontWeight: isEntry || wpIdx >= 0 || isHovered ? 700 : 500,
                    }}
                  >
                    <span>{label}</span>
                    {wpIdx >= 0 && (
                      <span className="text-[7px] font-bold" style={{ color: '#0D9488' }}>
                        W{wpIdx + 1}
                      </span>
                    )}
                    {hasDrone && (
                      <span className="w-1.5 h-1.5 rounded-full mt-0.5" style={{ background: '#0D9488' }} />
                    )}
                  </button>
                );
              })
            )}
          </div>

          <div className="flex items-center justify-between px-3 py-1.5 border-t text-[9px] font-mono" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
            <span className="text-muted truncate pr-2">
              {hoverCell
                ? `CELL ${hoverCell.label} · (${hoverCell.x.toFixed(1)}, ${hoverCell.y.toFixed(1)}) m · CLICK TO PIN TARGET`
                : emptyHint}
            </span>
            <span className="shrink-0 font-semibold text-[#475569]">
              {customOrigin ? 'CUSTOM ORIGIN' : startLabel}
            </span>
          </div>
        </div>
      </div>
    );
  }

  const pal = getPalette(prefs.palette);
  const legendEntries: [string, string][] = [
    [pal.occupied, 'WALL'], [pal.free, 'FREE'], [pal.unknown, 'UNKNOWN'],
    [pal.frontier, 'FRONTIER'], [pal.survivor, 'SURVIVOR'], [pal.drone, 'DRONE'], [pal.waypoint, 'WAYPOINT'],
  ];

  const btn = 'flex items-center justify-center h-7 min-w-[26px] px-1.5 rounded border text-[10px] font-mono transition-colors';
  const idle = { color: '#475569', borderColor: '#E2E8F0', background: '#FFFFFF' };
  const on = { color: '#0D9488', borderColor: '#0D9488', background: 'rgba(13,148,136,0.10)' };

  return (
    <div ref={wrapRef} className={`relative w-full h-full overflow-hidden ${className}`}>
      <canvas ref={canvasRef} className="absolute inset-0 w-full h-full touch-none" style={{ display: 'block' }} />

      <div className={`absolute ${toolbarTopClass} flex flex-wrap items-center justify-end gap-1 z-10 pointer-events-none [&>*]:pointer-events-auto`}>
        <button type="button" className={btn} style={idle} title="Zoom out" onClick={() => setZoom(view.current.zoom / 1.4)}><Minus size={12} /></button>
        {!compactControls && (
          <span className="text-[10px] font-mono text-[#475569] w-9 text-center tabular-nums select-none">{zoomPct}%</span>
        )}
        <button type="button" className={btn} style={idle} title="Zoom in" onClick={() => setZoom(view.current.zoom * 1.4)}><Plus size={12} /></button>
        <button type="button" className={btn} style={idle} title="Reset view (double-click map)" onClick={resetView}><Maximize size={12} /></button>
        <button type="button" className={btn} style={prefs.follow ? on : idle} title="Center & follow drone"
                onClick={() => { setPrefs(p => ({ ...p, follow: !p.follow })); dirty.current = true; }}>
          <LocateFixed size={12} />
        </button>
        {!compactControls && (
          <>
            <button type="button" className={btn} style={prefs.rot ? on : idle}
                    title="Rotate 90 deg"
                    onClick={() => { setPrefs(p => ({ ...p, rot: (p.rot + 1) % 4 })); dirty.current = true; }}>
              <RotateCw size={12} /><span className="ml-0.5 tabular-nums">{prefs.rot * 90}</span>
            </button>
            <button type="button" className={btn} style={prefs.mirror ? on : idle} title="Mirror L/R"
                    onClick={() => { setPrefs(p => ({ ...p, mirror: !p.mirror })); dirty.current = true; }}>
              MIR
            </button>
            {onClearTrail && (
              <button type="button" className={btn} style={idle} title="Clear flight trail" onClick={onClearTrail}>
                CLR TRAIL
              </button>
            )}
            <button type="button" className={btn} style={layersOpen ? on : idle} title="Map Layers" onClick={() => setLayersOpen(o => !o)}>
              <Layers size={12} />
            </button>
          </>
        )}
      </div>

      {layersOpen && !compactControls && (
        <div className="glass-panel absolute top-11 right-3 z-20 rounded-md p-2.5 flex flex-col gap-1.5">
          {LAYER_LABELS.map(([k, label]) => (
            <label key={k} className="flex items-center gap-2 text-[10px] font-mono text-[#475569] cursor-pointer select-none hover:text-text">
              <input type="checkbox" checked={prefs.layers[k]}
                     onChange={() => { setPrefs(p => ({ ...p, layers: { ...p.layers, [k]: !p.layers[k] } })); dirty.current = true; }} />
              {label}
            </label>
          ))}
          <div className="border-t pt-1.5 mt-0.5 flex items-center justify-between gap-2 text-[10px] font-mono text-muted" style={{ borderColor: '#E2E8F0' }}>
            <span>THEME</span>
            <button
              type="button"
              onClick={() => { setPrefs(p => ({ ...p, palette: p.palette === 'studio' ? 'rviz' : 'studio' })); dirty.current = true; }}
              className="px-1.5 py-0.5 rounded border text-[9px] uppercase font-semibold"
              style={{ borderColor: '#0D9488', color: '#0D9488', background: 'rgba(13,148,136,0.10)' }}
            >
              {prefs.palette === 'studio' ? 'Daylight Studio' : 'RViz Contrast'}
            </button>
          </div>
        </div>
      )}

      {!compactControls && (
        <div className="glass-panel absolute bottom-3 right-3 z-10 rounded-md select-none">
          <button type="button" onClick={() => setLegendOpen(o => !o)}
                  className="flex items-center gap-1 w-full px-2 py-1 text-[9px] font-mono tracking-widest text-muted hover:text-text">
            <Crosshair size={9} /> LEGEND {legendOpen ? '–' : '+'}
          </button>
          {legendOpen && (
            <div className="grid grid-cols-2 gap-x-3 gap-y-0.5 px-2 pb-1.5">
              {legendEntries.map(([color, label]) => (
                <span key={label} className="flex items-center gap-1 text-[9px] font-mono text-[#475569]">
                  <span className="inline-block w-2 h-2 rounded-[2px]" style={{ background: color, border: '1px solid #CBD5E1' }} />
                  {label}
                </span>
              ))}
            </div>
          )}
        </div>
      )}
    </div>
  );
}

export const OccupancyGridMap = memo(OccupancyGridMapImpl);

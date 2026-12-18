import { memo, useCallback, useEffect, useRef, useState } from 'react';
import { Crosshair, Layers, LocateFixed, Maximize, Minus, Plus, RotateCw } from 'lucide-react';
import type { OccupancyGrid, TrajectoryPoint, Survivor } from '@/types';
import type { ArenaGrid } from '@/store';

// ─── Map renderer ─────────────────────────────────────────────

// Cells use RViz's "map" colour scheme (white floor, grey unknown, black walls), at the team's
// request (2026-10-03): the original near-black greys made the same map hard to read.
const CELL_COLORS = {
  unknown:    '#808080',
  free:       '#FFFFFF',
  occupied:   '#000000',
  explored:   '#E0E0E0',
  frontier:   '#332800',
  drone:      '#00F0FF',
  trajectory: '#00F0FF',
  survivor:   '#00FF41',
  start:      '#FFB000',
  waypoint:   '#E040FB',   // next waypoint: magenta, distinct from drone/survivor/start/frontier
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
const PREFS_KEY = 'nidar_map_view_v1';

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
}

const DEFAULT_PREFS: ViewPrefs = {
  layers: { grid: true, survivors: true, trail: true, waypoint: true, frontier: true, axes: true },
  rot: 0, mirror: false, follow: false,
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
    };
  } catch {
    return DEFAULT_PREFS;
  }
}

const LAYER_LABELS: [keyof Layers, string][] = [
  ['grid', 'Grid boxes'], ['survivors', 'Survivors / hotspots'], ['trail', 'Flight trail'],
  ['waypoint', 'Next waypoint'], ['frontier', 'Frontier'], ['axes', 'World axes'],
];

const LEGEND: [string, string][] = [
  [CELL_COLORS.occupied, 'WALL'], [CELL_COLORS.free, 'FREE'], [CELL_COLORS.unknown, 'UNKNOWN'],
  ['#FFD27A', 'FRONTIER'], [CELL_COLORS.survivor, 'SURVIVOR'], ['#FF5500', 'HOTSPOT'],
  [CELL_COLORS.drone, 'DRONE'], [CELL_COLORS.waypoint, 'NEXT WP'],
];

/** One ImageData pixel per map cell, rows flipped so north (+Y) is up, built once per map
 *  update. It is drawn scaled with smoothing off, so zoom and pan never touch the cells again
 *  (a 0.05 m arena map has ~118k cells). */
function buildCellLayer(map: OccupancyGrid, showFrontier: boolean): HTMLCanvasElement {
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
  const cUnknown = pack(0x80, 0x80, 0x80), cWall = pack(0, 0, 0), cFree = pack(255, 255, 255);
  const cExplored = pack(0xE0, 0xE0, 0xE0), cFrontier = pack(0xFF, 0xD2, 0x7A);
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
  emptyHint = 'FAST-LIO2 local occupancy grid offline. Connect physical drone to begin GPS-denied 2D mapping.',
  className = '',
}: OccupancyGridMapProps) {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const [prefs, setPrefs] = useState<ViewPrefs>(loadPrefs);
  const [zoomPct, setZoomPct] = useState(100);
  const [layersOpen, setLayersOpen] = useState(false);
  const [legendOpen, setLegendOpen] = useState(true);

  // Everything the draw loop reads lives in refs: the loop is set up once per map presence and
  // never re-created by the 10 Hz telemetry re-renders, which only mark the view dirty.
  const propsRef = useRef({ map, droneX, droneY, droneYaw, trajectory, survivors, grid, startPoint, startLabel, nextWaypoint });
  propsRef.current = { map, droneX, droneY, droneYaw, trajectory, survivors, grid, startPoint, startLabel, nextWaypoint };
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
    let layer: { src: OccupancyGrid; frontier: boolean; canvas: HTMLCanvasElement } | null = null;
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

    // ── Pointer: drag = pan (turns follow off), wheel = zoom at the cursor, double click = reset
    let drag: { id: number; x: number; y: number } | null = null;
    const onDown = (e: PointerEvent) => {
      if (e.button !== 0) return;
      drag = { id: e.pointerId, x: e.clientX, y: e.clientY };
      canvas.setPointerCapture(e.pointerId);
      canvas.style.cursor = 'grabbing';
    };
    const onMove = (e: PointerEvent) => {
      if (!drag || drag.id !== e.pointerId) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      drag.x = e.clientX; drag.y = e.clientY;
      if (prefsRef.current.follow && (dx || dy)) setPrefs(p => ({ ...p, follow: false }));
      view.current.panX += dx;
      view.current.panY += dy;
      dirty.current = true;
    };
    const onUp = (e: PointerEvent) => {
      if (drag && drag.id === e.pointerId) { drag = null; canvas.style.cursor = 'grab'; }
    };
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const r = canvas.getBoundingClientRect();
      setZoom(view.current.zoom * Math.exp(-e.deltaY * 0.0015), { x: e.clientX - r.left, y: e.clientY - r.top });
    };
    canvas.style.cursor = 'grab';
    canvas.addEventListener('pointerdown', onDown);
    canvas.addEventListener('pointermove', onMove);
    canvas.addEventListener('pointerup', onUp);
    canvas.addEventListener('pointercancel', onUp);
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

      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = '#09090B';
      ctx.fillRect(0, 0, W, H);

      // ── Cells ── (cached per map update; zoom, pan and rotation only change the transform)
      if (!layer || layer.src !== m || layer.frontier !== pf.layers.frontier) {
        layer = { src: m, frontier: pf.layers.frontier, canvas: buildCellLayer(m, pf.layers.frontier) };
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
              ctx.fillStyle = 'rgba(0,255,65,0.09)';
              ctx.fillRect(x0, y0, w, h);
              ctx.strokeStyle = 'rgba(0,255,65,0.8)';
              ctx.lineWidth = 1.5;
              ctx.setLineDash([4, 3]);
            } else {
              ctx.strokeStyle = 'rgba(82,82,91,0.55)';
              ctx.lineWidth = 0.75;
            }
            ctx.strokeRect(x0, y0, w, h);
            ctx.setLineDash([]);
            ctx.font = `${isTagged ? 'bold ' : ''}${fs}px ${MONO}`;
            ctx.fillStyle = isTagged ? '#00FF41' : 'rgba(113,113,122,0.9)';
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
        ctx.strokeStyle = 'rgba(0,240,255,0.45)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([3, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // ── Survivors ── (hotspot area, then the marker)
      if (pf.layers.survivors) {
        P.survivors.forEach(surv => {
          if (surv.position.x === null || surv.position.y === null) return;
          const { cx, cy } = tf(surv.position.x, surv.position.y);
          const pulse = 0.7 + 0.3 * Math.sin(ts * 0.0035 + surv.id);
          const r = HOTSPOT_RADIUS_M * pxPerM;
          const heat = ctx.createRadialGradient(cx, cy, 0, cx, cy, r);
          heat.addColorStop(0, `rgba(255,0,60,${0.55 * pulse})`);
          heat.addColorStop(0.45, `rgba(255,85,0,${0.3 * pulse})`);
          heat.addColorStop(1, 'rgba(255,176,0,0)');
          ctx.beginPath();
          ctx.arc(cx, cy, r, 0, Math.PI * 2);
          ctx.fillStyle = heat;
          ctx.fill();
          ctx.beginPath();
          ctx.arc(cx, cy, 8 * pulse, 0, Math.PI * 2);
          ctx.fillStyle = `rgba(0,255,65,${0.14 * pulse})`;
          ctx.fill();
          ctx.beginPath();
          ctx.arc(cx, cy, 5, 0, Math.PI * 2);
          ctx.fillStyle = '#00FF41';
          ctx.fill();
          ctx.strokeStyle = 'rgba(0,0,0,0.6)';
          ctx.lineWidth = 1;
          ctx.stroke();
          ctx.font = `bold 9px ${MONO}`;
          ctx.fillStyle = '#00FF41';
          ctx.textAlign = 'center';
          ctx.fillText(surv.gridLabel ? `S${surv.id} · ${surv.gridLabel}` : `S${surv.id}`, cx, cy - 10);
        });
      }

      // ── Start/Exit marker ──
      {
        const { cx, cy } = tf(P.startPoint.x, P.startPoint.y);
        const pulse = 0.6 + 0.4 * Math.sin(ts * 0.003);
        ctx.beginPath();
        ctx.arc(cx, cy, 10 * pulse, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(255,176,0,${0.12 * pulse})`;
        ctx.fill();
        ctx.beginPath();
        ctx.arc(cx, cy, 5, 0, Math.PI * 2);
        ctx.fillStyle = '#FFB000';
        ctx.fill();
        ctx.font = `8px ${MONO}`;
        ctx.fillStyle = '#FFB000';
        ctx.textAlign = 'center';
        ctx.fillText(P.startLabel, cx, cy - 12);
      }

      // ── Next waypoint ── ring + diamond, thin line from the drone, label with distance
      const wp = P.nextWaypoint;
      if (pf.layers.waypoint && wp && Number.isFinite(wp.x) && Number.isFinite(wp.y)) {
        const w = tf(wp.x, wp.y);
        const col = CELL_COLORS.waypoint;
        if (P.droneX !== null && P.droneY !== null) {
          const dp = tf(P.droneX, P.droneY);
          ctx.beginPath();
          ctx.moveTo(dp.cx, dp.cy);
          ctx.lineTo(w.cx, w.cy);
          ctx.strokeStyle = 'rgba(224,64,251,0.85)';
          ctx.lineWidth = 1;
          ctx.stroke();
        }
        const pulse = 0.5 + 0.5 * Math.sin(ts * 0.005);
        ctx.beginPath();
        ctx.arc(w.cx, w.cy, 9 + 4 * pulse, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(224,64,251,${0.55 - 0.3 * pulse})`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(w.cx, w.cy - 7); ctx.lineTo(w.cx + 7, w.cy); ctx.lineTo(w.cx, w.cy + 7); ctx.lineTo(w.cx - 7, w.cy);
        ctx.closePath();
        ctx.fillStyle = col;
        ctx.fill();
        ctx.strokeStyle = '#09090B';
        ctx.lineWidth = 1.25;
        ctx.stroke();
        const dist = P.droneX !== null && P.droneY !== null ? Math.hypot(wp.x - P.droneX, wp.y - P.droneY) : null;
        const text = dist === null ? 'WP' : `WP ${dist.toFixed(1)} m`;
        ctx.font = `bold 10px ${MONO}`;
        const tw = ctx.measureText(text).width;
        const lx = Math.min(Math.max(w.cx + 12, 4), W - tw - 12), ly = Math.min(Math.max(w.cy - 12, 14), H - 8);
        ctx.fillStyle = 'rgba(9,9,11,0.82)';
        ctx.fillRect(lx - 3, ly - 11, tw + 6, 14);
        ctx.strokeStyle = 'rgba(224,64,251,0.7)';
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

        ctx.beginPath();
        ctx.arc(cx, cy, armL * 1.3, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(0,240,255,0.08)';
        ctx.fill();
        angles.forEach(an => {
          ctx.beginPath();
          ctx.moveTo(cx, cy);
          ctx.lineTo(cx + Math.cos(an) * armL, cy + Math.sin(an) * armL);
          ctx.strokeStyle = '#00F0FF';
          ctx.lineWidth = 2;
          ctx.stroke();
        });
        angles.forEach(an => {
          ctx.beginPath();
          ctx.arc(cx + Math.cos(an) * armL, cy + Math.sin(an) * armL, armL * 0.35, 0, Math.PI * 2);
          ctx.strokeStyle = 'rgba(0,240,255,0.55)';
          ctx.lineWidth = 1.5;
          ctx.stroke();
        });
        ctx.beginPath();
        ctx.arc(cx, cy, 4, 0, Math.PI * 2);
        ctx.fillStyle = '#00F0FF';
        ctx.shadowColor = '#00F0FF';
        ctx.shadowBlur = 8;
        ctx.fill();
        ctx.shadowBlur = 0;
        ctx.beginPath();
        ctx.moveTo(cx + Math.cos(yaw) * 14, cy + Math.sin(yaw) * 14);
        ctx.lineTo(cx + Math.cos(yaw + 2.6) * 8, cy + Math.sin(yaw + 2.6) * 8);
        ctx.lineTo(cx + Math.cos(yaw - 2.6) * 8, cy + Math.sin(yaw - 2.6) * 8);
        ctx.closePath();
        ctx.fillStyle = '#00F0FF';
        ctx.fill();
      }

      // ── World axes ──
      if (pf.layers.axes) {
        const org = tf(0, 0), xe = tf(1.5, 0), ye = tf(0, 1.5);
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(org.cx, org.cy); ctx.lineTo(xe.cx, xe.cy);
        ctx.strokeStyle = '#FF003C'; ctx.stroke();
        ctx.beginPath(); ctx.moveTo(org.cx, org.cy); ctx.lineTo(ye.cx, ye.cy);
        ctx.strokeStyle = '#00FF41'; ctx.stroke();
        ctx.font = `8px ${MONO}`;
        ctx.textAlign = 'left';
        ctx.fillStyle = '#FF003C'; ctx.fillText('+X', xe.cx + 2, xe.cy + 4);
        ctx.fillStyle = '#00FF41'; ctx.fillText('+Y', ye.cx + 2, ye.cy + 4);
      }

      // ── Scale bar (bottom-left) ──
      {
        const meters = niceLength(80 / pxPerM);
        const barPx = meters * pxPerM;
        const bx = 14, by = H - 16;
        ctx.beginPath();
        ctx.moveTo(bx, by - 3); ctx.lineTo(bx, by); ctx.lineTo(bx + barPx, by); ctx.lineTo(bx + barPx, by - 3);
        ctx.strokeStyle = '#D4D4D8'; ctx.lineWidth = 1.5; ctx.stroke();
        ctx.font = `9px ${MONO}`;
        ctx.fillStyle = '#D4D4D8'; ctx.textAlign = 'left';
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
        ctx.fillStyle = 'rgba(9,9,11,0.72)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(63,63,70,0.9)';
        ctx.lineWidth = 0.75;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(nx0 + ux * r, ny0 + uy * r);
        ctx.lineTo(nx0 - ux * r * 0.55 - uy * 5, ny0 - uy * r * 0.55 + ux * 5);
        ctx.lineTo(nx0 - ux * r * 0.2, ny0 - uy * r * 0.2);
        ctx.lineTo(nx0 - ux * r * 0.55 + uy * 5, ny0 - uy * r * 0.55 - ux * 5);
        ctx.closePath();
        ctx.fillStyle = '#FF003C';
        ctx.fill();
        ctx.font = `bold 9px ${MONO}`;
        ctx.fillStyle = '#E4E4E7';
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
        className={`relative flex flex-col items-center justify-center h-full w-full select-none p-6 pt-12 ${className}`}
        style={{
          background: '#09090B',
          backgroundImage: `
            linear-gradient(rgba(39,39,42,0.25) 1px, transparent 1px),
            linear-gradient(90deg, rgba(39,39,42,0.25) 1px, transparent 1px)
          `,
          backgroundSize: '36px 36px',
        }}
      >
        {/* Interactive Arena Blueprint Grid */}
        <div className="relative w-full max-w-[440px] aspect-square flex flex-col border" style={{ borderColor: '#27272A', background: 'rgba(17,17,19,0.82)' }}>
          <div className="flex items-center justify-between px-3 py-1.5 border-b text-[9px] font-mono tracking-widest uppercase" style={{ borderColor: '#27272A' }}>
            <span className="text-muted">ARENA GRID ({g.cellsX}×{g.cellsY} · {g.cellSize}M CELLS)</span>
            <span style={{ color: '#FFB000' }}>AWAITING /MAP_2D</span>
          </div>

          <div
            className="flex-1 grid gap-px p-2"
            style={{
              gridTemplateColumns: `repeat(${g.cellsX}, minmax(0, 1fr))`,
              background: '#18181B',
            }}
            onMouseLeave={() => setHoverCell(null)}
          >
            {rows.map((gy) =>
              cols.map((gx) => {
                const label = cellLabel(gx, gy);
                const cx = g.originX + (gx + 0.5) * g.cellSize;
                const cy = g.originY + (gy + 0.5) * g.cellSize;
                const isEntry = startPoint
                  && Math.abs(startPoint.x - cx) <= g.cellSize * 0.65
                  && Math.abs(startPoint.y - cy) <= g.cellSize * 0.65;
                const isHovered = hoverCell?.label === label;
                const hasDrone = droneX !== null && droneY !== null
                  && Math.abs(droneX - cx) <= g.cellSize * 0.5
                  && Math.abs(droneY - cy) <= g.cellSize * 0.5;
                const hasSurv = survivors.some(
                  (s) => s.position.x !== null && s.position.y !== null
                    && Math.abs(s.position.x - cx) <= g.cellSize * 0.5
                    && Math.abs(s.position.y - cy) <= g.cellSize * 0.5
                );

                return (
                  <div
                    key={label}
                    onMouseEnter={() => setHoverCell({ label, x: cx, y: cy })}
                    className="relative flex items-center justify-center text-[9px] font-mono transition-colors cursor-crosshair"
                    style={{
                      background: isHovered
                        ? 'rgba(0,240,255,0.16)'
                        : hasSurv
                        ? 'rgba(0,255,65,0.14)'
                        : isEntry
                        ? 'rgba(255,176,0,0.14)'
                        : '#0c0c0f',
                      border: isHovered
                        ? '1px solid rgba(0,240,255,0.6)'
                        : hasDrone
                        ? '1px solid #00F0FF'
                        : '1px solid #1f1f24',
                      color: isHovered ? '#00F0FF' : isEntry ? '#FFB000' : '#52525B',
                    }}
                  >
                    {label}
                  </div>
                );
              })
            )}
          </div>

          <div className="flex items-center justify-between px-3 py-1.5 border-t text-[9px] font-mono" style={{ borderColor: '#27272A', background: '#111113' }}>
            <span className="text-muted">
              {hoverCell
                ? `CELL ${hoverCell.label}  ·  CENTER (${hoverCell.x.toFixed(1)}, ${hoverCell.y.toFixed(1)}) m`
                : emptyHint}
            </span>
            <span style={{ color: '#FFB000' }}>{startLabel}</span>
          </div>
        </div>
      </div>
    );
  }

  const btn = 'flex items-center justify-center h-6 min-w-[24px] px-1 rounded border text-[10px] font-mono transition-colors';
  const idle = { color: '#A1A1AA', borderColor: '#27272A', background: 'rgba(17,17,19,0.85)' };
  const on = { color: '#00F0FF', borderColor: 'rgba(0,240,255,0.5)', background: 'rgba(0,240,255,0.1)' };

  return (
    <div ref={wrapRef} className={`relative w-full h-full overflow-hidden ${className}`}>
      <canvas ref={canvasRef} className="absolute inset-0 w-full h-full touch-none" style={{ display: 'block' }} />

      <div className="absolute top-9 right-2 left-2 flex flex-wrap items-center justify-end gap-1 z-10 pointer-events-none [&>*]:pointer-events-auto">
        <button type="button" className={btn} style={idle} title="Zoom out" onClick={() => setZoom(view.current.zoom / 1.4)}><Minus size={12} /></button>
        <span className="text-[10px] font-mono text-muted w-9 text-center tabular-nums select-none">{zoomPct}%</span>
        <button type="button" className={btn} style={idle} title="Zoom in" onClick={() => setZoom(view.current.zoom * 1.4)}><Plus size={12} /></button>
        <button type="button" className={btn} style={idle} title="Reset view: zoom, pan, orientation (double-click the map)" onClick={resetView}><Maximize size={12} /></button>
        <button type="button" className={btn} style={prefs.follow ? on : idle} title="Follow the drone"
                onClick={() => { setPrefs(p => ({ ...p, follow: !p.follow })); dirty.current = true; }}>
          <LocateFixed size={12} />
        </button>
        <button type="button" className={btn} style={prefs.rot ? on : idle}
                title="Rotate the view 90 degrees (north arrow shows where north is)"
                onClick={() => { setPrefs(p => ({ ...p, rot: (p.rot + 1) % 4 })); dirty.current = true; }}>
          <RotateCw size={12} /><span className="ml-0.5 tabular-nums">{prefs.rot * 90}</span>
        </button>
        <button type="button" className={btn} style={prefs.mirror ? on : idle} title="Mirror the view left-right"
                onClick={() => { setPrefs(p => ({ ...p, mirror: !p.mirror })); dirty.current = true; }}>
          MIR
        </button>
        <button type="button" className={btn} style={layersOpen ? on : idle} title="Layers" onClick={() => setLayersOpen(o => !o)}>
          <Layers size={12} />
        </button>
      </div>

      {layersOpen && (
        <div className="absolute top-[68px] right-2 z-20 rounded border p-2 flex flex-col gap-1"
             style={{ background: 'rgba(17,17,19,0.96)', borderColor: '#3f3f46' }}>
          {LAYER_LABELS.map(([k, label]) => (
            <label key={k} className="flex items-center gap-2 text-[10px] font-mono text-muted cursor-pointer select-none">
              <input type="checkbox" checked={prefs.layers[k]}
                     onChange={() => { setPrefs(p => ({ ...p, layers: { ...p.layers, [k]: !p.layers[k] } })); dirty.current = true; }} />
              {label}
            </label>
          ))}
        </div>
      )}

      <div className="absolute bottom-2 right-2 z-10 rounded border select-none"
           style={{ background: 'rgba(9,9,11,0.82)', borderColor: '#27272A' }}>
        <button type="button" onClick={() => setLegendOpen(o => !o)}
                className="flex items-center gap-1 w-full px-1.5 py-0.5 text-[9px] font-mono tracking-widest text-disabled hover:text-muted">
          <Crosshair size={9} /> LEGEND {legendOpen ? '–' : '+'}
        </button>
        {legendOpen && (
          <div className="grid grid-cols-2 gap-x-3 gap-y-0.5 px-1.5 pb-1.5">
            {LEGEND.map(([color, label]) => (
              <span key={label} className="flex items-center gap-1 text-[9px] font-mono text-muted">
                <span className="inline-block w-2 h-2 rounded-[2px]" style={{ background: color, border: '1px solid #71717A' }} />
                {label}
              </span>
            ))}
          </div>
        )}
      </div>
    </div>
  );
}

export const OccupancyGridMap = memo(OccupancyGridMapImpl);

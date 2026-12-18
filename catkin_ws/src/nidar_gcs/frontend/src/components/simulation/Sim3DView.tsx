import { useEffect, useRef, useState } from 'react';
import { RotateCcw, ZoomIn, ZoomOut } from 'lucide-react';
import type { DroneState, NextWaypoint, Survivor, TrajectoryPoint } from '@/types';
import type { ArenaInfo } from '@/store';

interface Sim3DViewProps {
  drone: DroneState;
  trajectory?: TrajectoryPoint[];
  arena?: ArenaInfo | null;
  survivors?: Survivor[];
  nextWaypoint?: NextWaypoint | null;
  className?: string;
}

interface ViewCam {
  az: number;    // radians rotation around Z
  tilt: number;  // vertical perspective squash (0.28..0.85)
  zoom: number;  // zoom multiplier
}

const DEFAULT_CAM: ViewCam = { az: Math.PI / 4, tilt: 0.48, zoom: 1.0 };

function project3D(
  wx: number,
  wy: number,
  wz: number,
  cx: number,
  cy: number,
  scale: number,
  cam: ViewCam
) {
  const cosA = Math.cos(cam.az);
  const sinA = Math.sin(cam.az);
  const rx = wx * cosA - wy * sinA;
  const ry = wx * sinA + wy * cosA;
  const sx = cx + rx * scale * cam.zoom;
  const sy = cy - ry * scale * cam.zoom * cam.tilt - wz * scale * cam.zoom * 0.85;
  return { x: sx, y: sy };
}

export function Sim3DView({
  drone,
  trajectory = [],
  arena = null,
  survivors = [],
  nextWaypoint = null,
  className = '',
}: Sim3DViewProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const camRef = useRef<ViewCam>({ ...DEFAULT_CAM });
  const dragRef = useRef<{ active: boolean; x: number; y: number; az: number; tilt: number }>({
    active: false, x: 0, y: 0, az: DEFAULT_CAM.az, tilt: DEFAULT_CAM.tilt,
  });
  const propsRef = useRef({ drone, trajectory, arena, survivors, nextWaypoint });
  propsRef.current = { drone, trajectory, arena, survivors, nextWaypoint };
  const [zoomPct, setZoomPct] = useState(100);

  const resetView = () => {
    camRef.current = { ...DEFAULT_CAM };
    setZoomPct(100);
  };

  const adjustZoom = (factor: number) => {
    const next = Math.max(0.5, Math.min(2.6, camRef.current.zoom * factor));
    camRef.current.zoom = next;
    setZoomPct(Math.round(next * 100));
  };

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const resize = () => {
      canvas.width = canvas.offsetWidth;
      canvas.height = canvas.offsetHeight;
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(canvas);

    const onDown = (e: PointerEvent) => {
      canvas.setPointerCapture(e.pointerId);
      dragRef.current = {
        active: true,
        x: e.clientX,
        y: e.clientY,
        az: camRef.current.az,
        tilt: camRef.current.tilt,
      };
    };

    const onMove = (e: PointerEvent) => {
      if (!dragRef.current.active) return;
      const dx = e.clientX - dragRef.current.x;
      const dy = e.clientY - dragRef.current.y;
      camRef.current.az = dragRef.current.az - dx * 0.008;
      camRef.current.tilt = Math.max(0.22, Math.min(0.92, dragRef.current.tilt + dy * 0.003));
    };

    const onUp = (e: PointerEvent) => {
      if (dragRef.current.active) {
        dragRef.current.active = false;
        try { canvas.releasePointerCapture(e.pointerId); } catch {}
      }
    };

    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      adjustZoom(e.deltaY < 0 ? 1.12 : 0.89);
    };

    canvas.addEventListener('pointerdown', onDown);
    canvas.addEventListener('pointermove', onMove);
    canvas.addEventListener('pointerup', onUp);
    canvas.addEventListener('pointercancel', onUp);
    canvas.addEventListener('wheel', onWheel, { passive: false });

    let frame = 0;
    let raf = 0;

    const draw = () => {
      frame++;
      const { drone: dr, trajectory: traj, arena: ar, survivors: survs, nextWaypoint: wp } = propsRef.current;
      const W = canvas.width;
      const H = canvas.height;
      if (!W || !H) {
        raf = requestAnimationFrame(draw);
        return;
      }

      ctx.clearRect(0, 0, W, H);
      ctx.fillStyle = '#09090B';
      ctx.fillRect(0, 0, W, H);

      const bounds = ar?.bounds ?? { x_min: -7.5, x_max: 7.5, y_min: -7.5, y_max: 7.5 };
      const spanX = Math.max(4, bounds.x_max - bounds.x_min);
      const spanY = Math.max(4, bounds.y_max - bounds.y_min);
      const span = Math.max(spanX, spanY);
      const midX = (bounds.x_min + bounds.x_max) * 0.5;
      const midY = (bounds.y_min + bounds.y_max) * 0.5;
      const scale = Math.min(W, H) / (span * 1.45);
      const cx = W * 0.5;
      const cy = H * 0.54;
      const cam = camRef.current;
      const p3 = (wx: number, wy: number, wz = 0) => project3D(wx - midX, wy - midY, wz, cx, cy, scale, cam);

      // ── Arena floor & competition grid ──
      const g = ar?.grid;
      if (g) {
        for (let gx = 0; gx < g.cellsX; gx++) {
          for (let gy = 0; gy < g.cellsY; gy++) {
            const x0 = g.originX + gx * g.cellSize;
            const y0 = g.originY + gy * g.cellSize;
            const c0 = p3(x0, y0);
            const c1 = p3(x0 + g.cellSize, y0);
            const c2 = p3(x0 + g.cellSize, y0 + g.cellSize);
            const c3 = p3(x0, y0 + g.cellSize);
            ctx.beginPath();
            ctx.moveTo(c0.x, c0.y); ctx.lineTo(c1.x, c1.y);
            ctx.lineTo(c2.x, c2.y); ctx.lineTo(c3.x, c3.y);
            ctx.closePath();
            ctx.fillStyle = (gx + gy) % 2 === 0 ? '#101014' : '#0d0d11';
            ctx.fill();
            ctx.strokeStyle = 'rgba(63,63,70,0.4)';
            ctx.lineWidth = 0.6;
            ctx.stroke();

            if (scale * cam.zoom > 16) {
              const center = p3(x0 + g.cellSize * 0.5, y0 + g.cellSize * 0.5);
              ctx.font = `9px JetBrains Mono, monospace`;
              ctx.fillStyle = 'rgba(113,113,122,0.55)';
              ctx.textAlign = 'center';
              ctx.fillText(`${String.fromCharCode(65 + gy)}${gx + 1}`, center.x, center.y + 3);
            }
          }
        }
      } else {
        for (let x = Math.floor(bounds.x_min); x <= Math.ceil(bounds.x_max); x++) {
          const a = p3(x, bounds.y_min), b = p3(x, bounds.y_max);
          ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y);
          ctx.strokeStyle = 'rgba(39,39,42,0.6)'; ctx.lineWidth = 0.6; ctx.stroke();
        }
        for (let y = Math.floor(bounds.y_min); y <= Math.ceil(bounds.y_max); y++) {
          const a = p3(bounds.x_min, y), b = p3(bounds.x_max, y);
          ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y);
          ctx.strokeStyle = 'rgba(39,39,42,0.6)'; ctx.lineWidth = 0.6; ctx.stroke();
        }
      }

      // ── 3D Arena Perimeter Walls (2.2 m height wireframe + translucent face) ──
      const wallH = 2.2;
      const wallCorners: [number, number][] = [
        [bounds.x_min, bounds.y_min],
        [bounds.x_max, bounds.y_min],
        [bounds.x_max, bounds.y_max],
        [bounds.x_min, bounds.y_max],
      ];
      for (let i = 0; i < 4; i++) {
        const [x1, y1] = wallCorners[i];
        const [x2, y2] = wallCorners[(i + 1) % 4];
        const b1 = p3(x1, y1, 0), b2 = p3(x2, y2, 0);
        const t1 = p3(x1, y1, wallH), t2 = p3(x2, y2, wallH);
        ctx.beginPath();
        ctx.moveTo(b1.x, b1.y); ctx.lineTo(b2.x, b2.y);
        ctx.lineTo(t2.x, t2.y); ctx.lineTo(t1.x, t1.y);
        ctx.closePath();
        ctx.fillStyle = 'rgba(0, 240, 255, 0.025)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(113, 113, 122, 0.65)';
        ctx.lineWidth = 1;
        ctx.stroke();
      }

      // ── Launch Pad & Entry/Exit ──
      if (ar?.launch_pad) {
        const lp = p3(ar.launch_pad.x, ar.launch_pad.y, 0.05);
        ctx.beginPath();
        ctx.arc(lp.x, lp.y, 7, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(0, 240, 255, 0.18)';
        ctx.fill();
        ctx.strokeStyle = '#00F0FF';
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.font = 'bold 9px JetBrains Mono, monospace';
        ctx.fillStyle = '#00F0FF';
        ctx.textAlign = 'center';
        ctx.fillText('PAD', lp.x, lp.y - 10);
      }

      const entryPt = ar?.entry ?? { x: 0, y: -7.5 };
      {
        const ep = p3(entryPt.x, entryPt.y, 0.1);
        const pulse = 0.65 + 0.35 * Math.sin(frame * 0.06);
        ctx.beginPath();
        ctx.arc(ep.x, ep.y, 9 * pulse, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(255,176,0,${0.18 * pulse})`;
        ctx.fill();
        ctx.beginPath();
        ctx.arc(ep.x, ep.y, 4, 0, Math.PI * 2);
        ctx.fillStyle = '#FFB000';
        ctx.fill();
        ctx.font = 'bold 9px JetBrains Mono, monospace';
        ctx.fillStyle = '#FFB000';
        ctx.textAlign = 'center';
        ctx.fillText('ENTRY / EXIT', ep.x, ep.y - 12);
      }

      // ── Trajectory ──
      if (traj.length > 1) {
        ctx.beginPath();
        traj.forEach((pt, i) => {
          const p = p3(pt.x, pt.y, 0.15);
          if (i === 0) ctx.moveTo(p.x, p.y);
          else ctx.lineTo(p.x, p.y);
        });
        ctx.strokeStyle = 'rgba(0,240,255,0.65)';
        ctx.lineWidth = 1.7;
        ctx.stroke();
      }

      // ── Next Waypoint ──
      if (wp) {
        const wz = wp.z ?? 1.2;
        const wFloor = p3(wp.x, wp.y, 0);
        const wPt = p3(wp.x, wp.y, wz);
        ctx.beginPath(); ctx.moveTo(wFloor.x, wFloor.y); ctx.lineTo(wPt.x, wPt.y);
        ctx.strokeStyle = 'rgba(224,64,251,0.45)'; ctx.setLineDash([3, 3]); ctx.stroke(); ctx.setLineDash([]);
        ctx.beginPath(); ctx.arc(wPt.x, wPt.y, 5, 0, Math.PI * 2);
        ctx.fillStyle = '#E040FB'; ctx.fill();
        ctx.font = 'bold 9px JetBrains Mono, monospace'; ctx.fillStyle = '#E040FB'; ctx.textAlign = 'center';
        ctx.fillText(wp.source || 'WP', wPt.x, wPt.y - 9);
      }

      // ── Survivors ──
      survs.forEach((s) => {
        if (s.position.x === null || s.position.y === null) return;
        const sz = s.position.z ?? 0.5;
        const sp = p3(s.position.x, s.position.y, sz);
        const pulse = 0.7 + 0.3 * Math.sin(frame * 0.08 + s.id);
        ctx.beginPath(); ctx.arc(sp.x, sp.y, 11 * pulse, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(0,255,65,0.14)'; ctx.fill();
        ctx.beginPath(); ctx.arc(sp.x, sp.y, 4.5, 0, Math.PI * 2);
        ctx.fillStyle = '#00FF41'; ctx.fill();
        ctx.font = 'bold 9px JetBrains Mono, monospace'; ctx.fillStyle = '#00FF41'; ctx.textAlign = 'center';
        ctx.fillText(`SV#${s.id} [${s.gridLabel}]`, sp.x, sp.y - 12);
      });

      // ── Drone ──
      const hasPos = dr.position.x !== null && dr.position.y !== null;
      const dxW = hasPos ? dr.position.x! : (ar?.launch_pad?.x ?? 0);
      const dyW = hasPos ? dr.position.y! : (ar?.launch_pad?.y ?? 0);
      const dzW = dr.position.z ?? 0;
      const dFloor = p3(dxW, dyW, 0);
      const dBody = p3(dxW, dyW, dzW);

      ctx.beginPath();
      ctx.ellipse(dFloor.x, dFloor.y, 9, 4.5, 0, 0, Math.PI * 2);
      ctx.fillStyle = hasPos ? 'rgba(0,240,255,0.14)' : 'rgba(113,113,122,0.12)';
      ctx.fill();

      ctx.beginPath(); ctx.moveTo(dFloor.x, dFloor.y); ctx.lineTo(dBody.x, dBody.y);
      ctx.strokeStyle = hasPos ? 'rgba(0,240,255,0.35)' : 'rgba(113,113,122,0.25)';
      ctx.lineWidth = 1; ctx.stroke();

      const yaw = (dr.attitude.yaw ?? 0) + cam.az;
      const armL = Math.max(10, scale * 0.42 * cam.zoom);
      const armAngles = [yaw + Math.PI / 4, yaw + 3 * Math.PI / 4, yaw - Math.PI / 4, yaw - 3 * Math.PI / 4];
      const droneColor = hasPos ? '#00F0FF' : '#71717A';

      armAngles.forEach((an) => {
        const rx = dBody.x + Math.cos(an) * armL;
        const ry = dBody.y - Math.sin(an) * armL * cam.tilt;
        ctx.beginPath(); ctx.moveTo(dBody.x, dBody.y); ctx.lineTo(rx, ry);
        ctx.strokeStyle = droneColor; ctx.lineWidth = 1.6; ctx.stroke();
        ctx.beginPath(); ctx.ellipse(rx, ry, armL * 0.35, armL * 0.18, 0, 0, Math.PI * 2);
        ctx.strokeStyle = hasPos ? 'rgba(0,240,255,0.65)' : 'rgba(113,113,122,0.45)';
        ctx.lineWidth = 1; ctx.stroke();
      });

      ctx.beginPath(); ctx.arc(dBody.x, dBody.y, 4, 0, Math.PI * 2);
      ctx.fillStyle = droneColor; ctx.fill();

      // Heading vector
      ctx.beginPath();
      ctx.moveTo(dBody.x, dBody.y);
      ctx.lineTo(dBody.x + Math.cos(yaw) * armL * 1.4, dBody.y - Math.sin(yaw) * armL * 1.4 * cam.tilt);
      ctx.strokeStyle = '#FFB000'; ctx.lineWidth = 1.8; ctx.stroke();

      if (hasPos) {
        const scanAngle = (frame * 0.05) % (Math.PI * 2);
        ctx.beginPath();
        ctx.arc(dBody.x, dBody.y, armL * 1.8, scanAngle, scanAngle + Math.PI * 0.65);
        ctx.strokeStyle = 'rgba(0,240,255,0.22)'; ctx.lineWidth = 2; ctx.stroke();
      }

      // ── Coordinate axes ──
      const orig = p3(0, 0, 0);
      const xEnd = p3(1.8, 0, 0);
      const yEnd = p3(0, 1.8, 0);
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(orig.x, orig.y); ctx.lineTo(xEnd.x, xEnd.y);
      ctx.strokeStyle = '#FF003C'; ctx.stroke();
      ctx.beginPath(); ctx.moveTo(orig.x, orig.y); ctx.lineTo(yEnd.x, yEnd.y);
      ctx.strokeStyle = '#00FF41'; ctx.stroke();
      ctx.font = '9px JetBrains Mono, monospace'; ctx.textAlign = 'left';
      ctx.fillStyle = '#FF003C'; ctx.fillText('+X', xEnd.x + 3, xEnd.y);
      ctx.fillStyle = '#00FF41'; ctx.fillText('+Y', yEnd.x + 3, yEnd.y);

      // ── Bottom Status Strip ──
      ctx.font = '10px JetBrains Mono, monospace';
      ctx.fillStyle = '#71717A';
      ctx.textAlign = 'left';
      ctx.fillText(
        `3D TACTICAL ARENA (${(ar?.name || 'ARENA').toUpperCase()})  ·  DRAG TO ORBIT  ·  SCROLL TO ZOOM`,
        12,
        H - 12
      );
      ctx.textAlign = 'right';
      ctx.fillStyle = hasPos ? '#00F0FF' : '#71717A';
      ctx.fillText(
        hasPos
          ? `X:${dr.position.x!.toFixed(2)}  Y:${dr.position.y!.toFixed(2)}  Z:${dzW.toFixed(2)} m`
          : 'STANDBY — SHOWING ARENA GEOMETRY',
        W - 12,
        H - 12
      );

      raf = requestAnimationFrame(draw);
    };

    raf = requestAnimationFrame(draw);
    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
      canvas.removeEventListener('pointerdown', onDown);
      canvas.removeEventListener('pointermove', onMove);
      canvas.removeEventListener('pointerup', onUp);
      canvas.removeEventListener('pointercancel', onUp);
      canvas.removeEventListener('wheel', onWheel);
    };
  }, []);

  const btn = 'flex items-center justify-center h-6 min-w-[24px] px-1.5 rounded border text-[10px] font-mono transition-colors';
  const style = { color: '#A1A1AA', borderColor: '#27272A', background: 'rgba(17,17,19,0.88)' };

  return (
    <div className={`relative w-full h-full overflow-hidden ${className}`}>
      <canvas
        ref={canvasRef}
        onDoubleClick={resetView}
        className="w-full h-full cursor-grab active:cursor-grabbing touch-none"
        style={{ display: 'block' }}
      />
      <div className="absolute top-9 right-2 flex items-center gap-1 z-10">
        <button type="button" className={btn} style={style} title="Zoom out" onClick={() => adjustZoom(0.85)}>
          <ZoomOut size={12} />
        </button>
        <span className="text-[10px] font-mono text-muted w-9 text-center tabular-nums select-none">{zoomPct}%</span>
        <button type="button" className={btn} style={style} title="Zoom in" onClick={() => adjustZoom(1.18)}>
          <ZoomIn size={12} />
        </button>
        <button type="button" className={btn} style={style} title="Reset 3D orbit & zoom" onClick={resetView}>
          <RotateCcw size={11} />
        </button>
      </div>
    </div>
  );
}

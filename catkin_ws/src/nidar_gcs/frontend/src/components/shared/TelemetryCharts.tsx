import { memo, useEffect, useState } from 'react';
import {
  ResponsiveContainer,
  AreaChart,
  Area,
  LineChart,
  Line,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
} from 'recharts';
import { Activity, Pause, Play, Trash2 } from 'lucide-react';
import type { DroneState, WallClearance } from '@/types';

interface TelemetrySample {
  tLabel: string;
  alt: number | null;
  speed: number | null;
  batteryPct: number | null;
  voltage: number | null;
  clearance: number | null;
}

interface TelemetryChartsProps {
  drone: DroneState;
  clearance: WallClearance | null;
  accent?: string;
}

type Channel = 'altitude' | 'speed' | 'battery' | 'clearance';

const CHANNELS: { id: Channel; label: string; color: string; unit: string }[] = [
  { id: 'altitude',  label: 'ALTITUDE (Z)',    color: '#00F0FF', unit: 'm' },
  { id: 'speed',     label: 'GROUND SPEED',    color: '#00FF41', unit: 'm/s' },
  { id: 'battery',   label: 'BATTERY %',       color: '#FFB000', unit: '%' },
  { id: 'clearance', label: 'WALL CLEARANCE',  color: '#E040FB', unit: 'm' },
];

const MAX_SAMPLES = 120;

export const TelemetryCharts = memo(function TelemetryCharts({
  drone,
  clearance,
  accent = '#00F0FF',
}: TelemetryChartsProps) {
  const [samples, setSamples] = useState<TelemetrySample[]>([]);
  const [paused, setPaused] = useState(false);
  const [channel, setChannel] = useState<Channel>('altitude');

  const hasTelemetry =
    drone.position.z !== null ||
    drone.velocity.x !== null ||
    drone.battery.percentage !== null ||
    (clearance !== null && clearance.d !== null);

  useEffect(() => {
    if (paused || !hasTelemetry) return;

    const now = new Date();
    const tLabel = now.toTimeString().slice(0, 8);
    const speed =
      drone.velocity.x !== null && drone.velocity.y !== null
        ? Number(Math.hypot(drone.velocity.x, drone.velocity.y).toFixed(3))
        : null;

    const sample: TelemetrySample = {
      tLabel,
      alt: drone.position.z !== null ? Number(drone.position.z.toFixed(3)) : null,
      speed,
      batteryPct: drone.battery.percentage !== null ? Number(drone.battery.percentage.toFixed(1)) : null,
      voltage: drone.battery.voltage !== null ? Number(drone.battery.voltage.toFixed(2)) : null,
      clearance: clearance?.fresh && clearance.d !== null ? Number(clearance.d.toFixed(3)) : null,
    };

    setSamples((prev) => {
      const next = [...prev, sample];
      return next.length > MAX_SAMPLES ? next.slice(next.length - MAX_SAMPLES) : next;
    });
  }, [
    paused,
    hasTelemetry,
    drone.timestamp,
    drone.position.z,
    drone.velocity.x,
    drone.velocity.y,
    drone.battery.percentage,
    drone.battery.voltage,
    clearance,
  ]);

  const activeMeta = CHANNELS.find((c) => c.id === channel) || CHANNELS[0];
  const dataKey =
    channel === 'altitude'
      ? 'alt'
      : channel === 'speed'
      ? 'speed'
      : channel === 'battery'
      ? 'batteryPct'
      : 'clearance';

  return (
    <div className="flex flex-col w-full h-full" style={{ background: '#09090B' }}>
      {/* Channel Selector Toolbar */}
      <div
        className="flex flex-wrap items-center justify-between gap-2 px-3 pt-10 pb-2 border-b"
        style={{ borderColor: '#27272A', background: '#111113' }}
      >
        <div className="flex flex-wrap items-center gap-1.5">
          {CHANNELS.map((c) => {
            const active = c.id === channel;
            return (
              <button
                key={c.id}
                type="button"
                onClick={() => setChannel(c.id)}
                className="px-2.5 py-1 text-[10px] font-mono uppercase tracking-wider border transition-colors"
                style={{
                  borderColor: active ? c.color : '#27272A',
                  color: active ? c.color : '#A1A1AA',
                  background: active ? `${c.color}18` : 'transparent',
                }}
              >
                {c.label}
              </button>
            );
          })}
        </div>

        <div className="flex items-center gap-1.5">
          <span className="text-[9px] font-mono text-disabled tabular-nums mr-1">
            {samples.length} PTS
          </span>
          <button
            type="button"
            onClick={() => setPaused((p) => !p)}
            className="flex items-center gap-1 px-2 py-1 text-[9px] font-mono uppercase border"
            style={{
              borderColor: '#27272A',
              color: paused ? '#FFB000' : '#A1A1AA',
              background: '#18181B',
            }}
          >
            {paused ? <Play size={10} /> : <Pause size={10} />}
            {paused ? 'RESUME' : 'PAUSE'}
          </button>
          <button
            type="button"
            onClick={() => setSamples([])}
            className="flex items-center gap-1 px-2 py-1 text-[9px] font-mono uppercase border text-muted hover:text-text"
            style={{ borderColor: '#27272A', background: '#18181B' }}
          >
            <Trash2 size={10} />
            CLEAR
          </button>
        </div>
      </div>

      {/* Main Chart Body */}
      <div className="flex-1 p-4 min-h-0">
        {samples.length < 2 ? (
          <div className="w-full h-full flex flex-col items-center justify-center text-center gap-2 border border-dashed" style={{ borderColor: '#27272A' }}>
            <Activity size={24} color={accent} className="opacity-70" />
            <div className="text-[11px] font-mono uppercase tracking-[0.2em] text-muted">
              AWAITING LIVE TELEMETRY STREAM
            </div>
            <p className="text-[10px] font-mono text-disabled max-w-md leading-relaxed">
              Time-series charts for {activeMeta.label.toLowerCase()} will plot automatically in real time as drone telemetry packets arrive.
            </p>
          </div>
        ) : (
          <div className="w-full h-full flex flex-col gap-3">
            <div className="flex-1 min-h-0">
              <ResponsiveContainer width="100%" height="100%">
                <AreaChart data={samples} margin={{ top: 10, right: 16, left: 0, bottom: 0 }}>
                  <defs>
                    <linearGradient id="telGrad" x1="0" y1="0" x2="0" y2="1">
                      <stop offset="5%" stopColor={activeMeta.color} stopOpacity={0.35} />
                      <stop offset="95%" stopColor={activeMeta.color} stopOpacity={0.02} />
                    </linearGradient>
                  </defs>
                  <CartesianGrid strokeDasharray="3 3" stroke="#1f1f23" />
                  <XAxis dataKey="tLabel" tick={{ fill: '#71717A', fontSize: 10, fontFamily: 'JetBrains Mono' }} minTickGap={24} />
                  <YAxis tick={{ fill: '#71717A', fontSize: 10, fontFamily: 'JetBrains Mono' }} width={46} />
                  <Tooltip
                    contentStyle={{
                      background: '#111113',
                      border: `1px solid ${activeMeta.color}`,
                      fontFamily: 'JetBrains Mono, monospace',
                      fontSize: '11px',
                      color: '#E4E4E7',
                    }}
                    formatter={(v: unknown) => [`${v} ${activeMeta.unit}`, activeMeta.label]}
                  />
                  <Area
                    type="monotone"
                    dataKey={dataKey}
                    stroke={activeMeta.color}
                    strokeWidth={2}
                    fillOpacity={1}
                    fill="url(#telGrad)"
                    isAnimationActive={false}
                    connectNulls
                  />
                </AreaChart>
              </ResponsiveContainer>
            </div>

            {/* Secondary Overview Strip: Altitude vs Speed */}
            <div className="h-28 border-t pt-2" style={{ borderColor: '#27272A' }}>
              <div className="text-[9px] font-mono uppercase tracking-widest text-disabled mb-1">
                ALTITUDE (CYAN) &amp; GROUND SPEED (GREEN) OVERLAY
              </div>
              <ResponsiveContainer width="100%" height="85%">
                <LineChart data={samples} margin={{ top: 2, right: 16, left: 0, bottom: 0 }}>
                  <CartesianGrid strokeDasharray="2 2" stroke="#1a1a1e" />
                  <XAxis dataKey="tLabel" hide />
                  <YAxis tick={{ fill: '#52525B', fontSize: 9, fontFamily: 'JetBrains Mono' }} width={36} />
                  <Line type="monotone" dataKey="alt" stroke="#00F0FF" strokeWidth={1.5} dot={false} isAnimationActive={false} connectNulls />
                  <Line type="monotone" dataKey="speed" stroke="#00FF41" strokeWidth={1.5} dot={false} isAnimationActive={false} connectNulls />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        )}
      </div>
    </div>
  );
});

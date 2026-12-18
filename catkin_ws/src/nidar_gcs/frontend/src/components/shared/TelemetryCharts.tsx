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
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
}

interface TelemetryChartsProps {
  drone: DroneState;
  clearance: WallClearance | null;
  accent?: string;
}

type Channel = 'altitude' | 'speed' | 'battery' | 'clearance' | 'attitude';

const CHANNELS: { id: Channel; label: string; color: string; unit: string }[] = [
  { id: 'altitude',  label: 'ALTITUDE (Z)',    color: '#0D9488', unit: 'm' },
  { id: 'speed',     label: 'GROUND SPEED',    color: '#059669', unit: 'm/s' },
  { id: 'battery',   label: 'BATTERY %',       color: '#D97706', unit: '%' },
  { id: 'clearance', label: 'WALL CLEARANCE',  color: '#0284C7', unit: 'm' },
  { id: 'attitude',  label: 'ATTITUDE R/P',    color: '#0D9488', unit: 'deg' },
];

const MAX_SAMPLES = 140;
const RAD2DEG = 180 / Math.PI;

export const TelemetryCharts = memo(function TelemetryCharts({
  drone,
  clearance,
  accent = '#0D9488',
}: TelemetryChartsProps) {
  const [samples, setSamples] = useState<TelemetrySample[]>([]);
  const [paused, setPaused] = useState(false);
  const [channel, setChannel] = useState<Channel>('altitude');

  const hasTelemetry =
    drone.position.z !== null ||
    drone.velocity.x !== null ||
    drone.battery.percentage !== null ||
    drone.attitude.roll !== null ||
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
      rollDeg: drone.attitude.roll !== null ? Number((drone.attitude.roll * RAD2DEG).toFixed(2)) : null,
      pitchDeg: drone.attitude.pitch !== null ? Number((drone.attitude.pitch * RAD2DEG).toFixed(2)) : null,
      yawDeg: drone.attitude.yaw !== null ? Number((drone.attitude.yaw * RAD2DEG).toFixed(1)) : null,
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
    drone.attitude.roll,
    drone.attitude.pitch,
    drone.attitude.yaw,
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
      : channel === 'clearance'
      ? 'clearance'
      : 'rollDeg';

  return (
    <div className="flex flex-col w-full h-full rounded-lg overflow-hidden border" style={{ background: '#FFFFFF', borderColor: '#E2E8F0', boxShadow: '0 1px 3px rgba(15, 23, 42, 0.06)' }}>
      {/* Channel Selector Toolbar */}
      <div
        className="flex flex-wrap items-center justify-between gap-2 px-3 py-2 border-b"
        style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}
      >
        <div className="flex flex-wrap items-center gap-1.5">
          {CHANNELS.map((c) => {
            const active = c.id === channel;
            return (
              <button
                key={c.id}
                type="button"
                onClick={() => setChannel(c.id)}
                className="px-2.5 py-1 rounded text-[10px] font-mono uppercase tracking-wider border transition-colors"
                style={{
                  borderColor: active ? c.color : '#E2E8F0',
                  color: active ? c.color : '#475569',
                  background: active ? `${c.color}16` : '#FFFFFF',
                  fontWeight: active ? 600 : 500,
                }}
              >
                {c.label}
              </button>
            );
          })}
        </div>

        <div className="flex items-center gap-1.5">
          <span className="text-[9px] font-mono text-muted tabular-nums mr-1">
            {samples.length} PTS
          </span>
          <button
            type="button"
            onClick={() => setPaused((p) => !p)}
            className="flex items-center gap-1 px-2 py-1 rounded text-[9px] font-mono uppercase border"
            style={{
              borderColor: '#E2E8F0',
              color: paused ? '#D97706' : '#475569',
              background: '#FFFFFF',
            }}
          >
            {paused ? <Play size={10} /> : <Pause size={10} />}
            {paused ? 'RESUME' : 'PAUSE'}
          </button>
          <button
            type="button"
            onClick={() => setSamples([])}
            className="flex items-center gap-1 px-2 py-1 rounded text-[9px] font-mono uppercase border text-[#475569] hover:text-text"
            style={{ borderColor: '#E2E8F0', background: '#FFFFFF' }}
          >
            <Trash2 size={10} />
            CLEAR
          </button>
        </div>
      </div>

      {/* Main Chart Body */}
      <div className="flex-1 p-4 min-h-0">
        {samples.length < 2 ? (
          <div className="w-full h-full rounded-md flex flex-col items-center justify-center text-center gap-2 border border-dashed" style={{ borderColor: '#CBD5E1', background: '#F8FAFC' }}>
            <Activity size={24} color={accent} className="opacity-80" />
            <div className="text-[11px] font-mono font-semibold uppercase tracking-[0.18em] text-[#0F172A]">
              AWAITING LIVE TELEMETRY STREAM
            </div>
            <p className="text-[10px] font-mono text-muted max-w-md leading-relaxed">
              Time-series curves for {activeMeta.label.toLowerCase()} plot in real time as drone telemetry packets stream in.
            </p>
          </div>
        ) : channel === 'attitude' ? (
          <ResponsiveContainer width="100%" height="100%">
            <LineChart data={samples} margin={{ top: 10, right: 16, left: 0, bottom: 0 }}>
              <CartesianGrid stroke="#E2E8F0" strokeDasharray="3 3" />
              <XAxis dataKey="tLabel" stroke="#64748B" tick={{ fill: '#64748B', fontSize: 10 }} minTickGap={24} />
              <YAxis stroke="#64748B" tick={{ fill: '#64748B', fontSize: 10 }} width={46} unit="°" />
              <Tooltip
                contentStyle={{ background: '#FFFFFF', border: '1px solid #CBD5E1', fontSize: 11, fontFamily: 'JetBrains Mono, monospace', color: '#0F172A' }}
              />
              <Line type="monotone" dataKey="rollDeg" name="Roll (deg)" stroke="#0D9488" strokeWidth={2} dot={false} isAnimationActive={false} />
              <Line type="monotone" dataKey="pitchDeg" name="Pitch (deg)" stroke="#0284C7" strokeWidth={2} dot={false} isAnimationActive={false} />
            </LineChart>
          </ResponsiveContainer>
        ) : (
          <div className="w-full h-full flex flex-col gap-3">
            <div className="flex-1 min-h-0">
              <ResponsiveContainer width="100%" height="100%">
                <AreaChart data={samples} margin={{ top: 10, right: 16, left: 0, bottom: 0 }}>
                  <defs>
                    <linearGradient id="telGradDaylight" x1="0" y1="0" x2="0" y2="1">
                      <stop offset="5%" stopColor={activeMeta.color} stopOpacity={0.25} />
                      <stop offset="95%" stopColor={activeMeta.color} stopOpacity={0.02} />
                    </linearGradient>
                  </defs>
                  <CartesianGrid stroke="#E2E8F0" strokeDasharray="3 3" />
                  <XAxis dataKey="tLabel" stroke="#64748B" tick={{ fill: '#64748B', fontSize: 10 }} minTickGap={24} />
                  <YAxis stroke="#64748B" tick={{ fill: '#64748B', fontSize: 10 }} width={46} unit={` ${activeMeta.unit}`} />
                  <Tooltip
                    contentStyle={{
                      background: '#FFFFFF',
                      border: `1px solid ${activeMeta.color}`,
                      fontSize: 11,
                      fontFamily: 'JetBrains Mono, monospace',
                      color: '#0F172A',
                    }}
                    labelStyle={{ color: '#64748B' }}
                  />
                  <Area
                    type="monotone"
                    dataKey={dataKey}
                    name={`${activeMeta.label} (${activeMeta.unit})`}
                    stroke={activeMeta.color}
                    strokeWidth={2}
                    fill="url(#telGradDaylight)"
                    isAnimationActive={false}
                    connectNulls
                  />
                </AreaChart>
              </ResponsiveContainer>
            </div>

            <div className="h-28 border-t pt-2" style={{ borderColor: '#E2E8F0' }}>
              <div className="text-[9px] font-mono uppercase tracking-widest text-muted mb-1">
                ALTITUDE (TEAL) VS GROUND SPEED (EMERALD)
              </div>
              <ResponsiveContainer width="100%" height="100%">
                <LineChart data={samples} margin={{ top: 4, right: 16, left: 0, bottom: 0 }}>
                  <CartesianGrid stroke="#E2E8F0" strokeDasharray="3 3" />
                  <XAxis dataKey="tLabel" hide />
                  <YAxis stroke="#64748B" tick={{ fill: '#64748B', fontSize: 9 }} width={40} />
                  <Tooltip
                    contentStyle={{ background: '#FFFFFF', border: '1px solid #CBD5E1', fontSize: 10, fontFamily: 'JetBrains Mono, monospace', color: '#0F172A' }}
                  />
                  <Line type="monotone" dataKey="alt" name="Altitude (m)" stroke="#0D9488" strokeWidth={1.6} dot={false} isAnimationActive={false} connectNulls />
                  <Line type="monotone" dataKey="speed" name="Speed (m/s)" stroke="#059669" strokeWidth={1.6} dot={false} isAnimationActive={false} connectNulls />
                </LineChart>
              </ResponsiveContainer>
            </div>
          </div>
        )}
      </div>
    </div>
  );
});

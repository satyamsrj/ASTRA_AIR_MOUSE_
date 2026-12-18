import { useEffect, useState } from 'react';
import { useNavigate } from 'react-router-dom';
import { Monitor, Radio, Cpu, Wifi, ChevronRight, Activity } from 'lucide-react';
import { API_BASE } from '@/services/apiBase';

interface SystemStatus {
  hardware_connected: boolean;
  simulation_running: boolean;
  sim_available?: boolean;
}

interface HardwareDefaults {
  host?: string;
  ros_port?: number;
  drone_name?: string;
}

// ─── Status badge ─────────────────────────────────────────────

function StatusBadge({ ok, warn, label }: { ok: boolean; warn?: boolean; label: string }) {
  const cls = ok ? 'text-green' : warn ? 'text-amber' : 'text-muted';
  const dot = ok ? 'online' : warn ? 'degraded' : 'idle';
  return (
    <div className={`flex items-center gap-1.5 text-[10px] font-mono tracking-wider uppercase ${cls}`}>
      <span className={`status-dot ${dot}`} />
      {label}
    </div>
  );
}

// ─── Environment Card ─────────────────────────────────────────

interface EnvCardProps {
  title: string;
  subtitle: string;
  description: string;
  tags: string[];
  statusItems: { ok: boolean; warn?: boolean; label: string }[];
  buttonLabel: string;
  buttonColor: 'cyan' | 'amber';
  icon: React.ReactNode;
  route: string;
  accentColor: string;
  borderColor: string;
  shortcut: string;
}

function EnvironmentCard({
  title, subtitle, description, tags, statusItems,
  buttonLabel, buttonColor, icon, route, accentColor, shortcut,
}: EnvCardProps) {
  const navigate = useNavigate();
  const isCyan = buttonColor === 'cyan';

  return (
    <div
      className="relative flex flex-col h-full cursor-pointer group rounded-xl bg-white border border-[#E2E8F0] transition-all duration-200 hover:-translate-y-0.5 hover:border-[#0D9488]"
      style={{ boxShadow: '0 1px 3px rgba(15, 23, 42, 0.06)' }}
      onClick={() => navigate(route)}
    >
      {/* Content */}
      <div className="flex flex-col flex-1 p-6 gap-4">
        <div className="flex items-start justify-between">
          <div
            className="p-2.5 rounded-lg"
            style={{ background: `${accentColor}14`, border: `1px solid ${accentColor}30` }}
          >
            {icon}
          </div>
          <div className="flex flex-col gap-1 items-end">
            {statusItems.map((s, i) => <StatusBadge key={i} ok={s.ok} warn={s.warn} label={s.label} />)}
          </div>
        </div>

        <div>
          <div className="flex items-center justify-between mb-1">
            <p className="text-[10px] font-mono font-semibold tracking-[0.18em] uppercase" style={{ color: accentColor }}>
              {subtitle}
            </p>
            <span className="text-[9px] font-mono text-muted rounded border border-[#E2E8F0] bg-[#F8FAFC] px-1.5 py-0.5">
              KEY [{shortcut}]
            </span>
          </div>
          <h2 className="text-2xl font-bold tracking-tight text-[#0F172A] uppercase" style={{ fontFamily: 'IBM Plex Sans, sans-serif' }}>
            {title}
          </h2>
          <p className="text-xs text-[#475569] mt-1.5 leading-relaxed" style={{ fontFamily: 'IBM Plex Sans, sans-serif' }}>
            {description}
          </p>
        </div>

        <div className="flex flex-wrap gap-1.5">
          {tags.map(tag => (
            <span
              key={tag}
              className="text-[9px] font-mono font-semibold tracking-wider uppercase px-2 py-0.5 rounded"
              style={{
                border: `1px solid ${accentColor}30`,
                color: accentColor,
                background: `${accentColor}10`,
              }}
            >
              {tag}
            </span>
          ))}
        </div>

        <div className="border-t border-[#E2E8F0]" />

        <div className="flex flex-col gap-1.5 flex-1">
          {[
            isCyan ? 'Live 2D occupancy grid & interactive 3D arena view' : 'Local 2D OccupancyGrid & 3D tactical view',
            isCyan ? 'PX4 SITL + FAST-LIO2 + FUEL autonomous exploration' : 'Wi-Fi ROS master + MAVLink telemetry radio',
            isCyan ? 'Live time-series telemetry & YOLO survivor detection' : 'RTSP camera + laptop YOLO26s ONNX inference',
            isCyan ? 'START / PAUSE / RESET & Emergency AUTO.LAND' : 'Two-step pre-flight & emergency abort controls',
          ].map(f => (
            <div key={f} className="flex items-center gap-2 text-xs text-[#475569]">
              <span className="w-1.5 h-1.5 rounded-full flex-shrink-0" style={{ background: accentColor }} />
              {f}
            </div>
          ))}
        </div>

        <button
          className="w-full flex items-center justify-center gap-3 py-3 rounded-lg text-sm font-semibold tracking-[0.12em] uppercase transition-all duration-200 text-white"
          style={{
            background: accentColor,
            fontFamily: 'IBM Plex Sans, sans-serif',
          }}
          onClick={(e) => { e.stopPropagation(); navigate(route); }}
        >
          {buttonLabel}
          <ChevronRight size={14} strokeWidth={2.5} />
        </button>
      </div>
    </div>
  );
}

// ─── Mode Selection Page ──────────────────────────────────────

export default function ModeSelection() {
  const navigate = useNavigate();
  const [backendUp, setBackendUp] = useState(false);
  const [sysStatus, setSysStatus] = useState<SystemStatus | null>(null);
  const [hwDefaults, setHwDefaults] = useState<HardwareDefaults | null>(null);

  useEffect(() => {
    let alive = true;
    const poll = async () => {
      try {
        const res = await fetch(`${API_BASE}/api/system/status`);
        if (res.ok && alive) {
          setBackendUp(true);
          setSysStatus(await res.json());
        } else if (alive) {
          setBackendUp(false);
        }
      } catch {
        if (alive) setBackendUp(false);
      }

      try {
        const res = await fetch(`${API_BASE}/api/hardware/defaults`);
        if (res.ok && alive) {
          setHwDefaults(await res.json());
        }
      } catch {
        // ignore if backend down
      }
    };

    poll();
    const id = setInterval(poll, 2000);
    return () => { alive = false; clearInterval(id); };
  }, []);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === '1') navigate('/simulation');
      else if (e.key === '2') navigate('/hardware');
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [navigate]);

  const simAvailable = sysStatus?.sim_available ?? false;
  const simRunning = sysStatus?.simulation_running ?? false;
  const hwConnected = sysStatus?.hardware_connected ?? false;
  const jetsonTarget = hwDefaults?.host ? `${hwDefaults.host}:${hwDefaults.ros_port ?? 11311}` : 'JETSON STANDBY';

  return (
    <div
      className="relative h-screen overflow-y-auto flex flex-col items-center justify-center px-6 py-6"
      style={{ background: '#F4F6F8', fontFamily: 'IBM Plex Sans, sans-serif' }}
    >
      {/* Background grid */}
      <div
        className="fixed inset-0 pointer-events-none"
        style={{
          backgroundImage: `
            linear-gradient(#CBD5E1 1px, transparent 1px),
            linear-gradient(90deg, #CBD5E1 1px, transparent 1px)
          `,
          backgroundSize: '40px 40px',
          opacity: 0.4,
        }}
      />

      <div className="relative z-10 w-full max-w-5xl flex flex-col items-center gap-6">
        {/* ── Header ── */}
        <div className="flex flex-col items-center gap-2 text-center">
          <div className="flex items-center gap-3">
            <div className="w-8 h-px" style={{ background: 'linear-gradient(90deg, transparent, #0D9488)' }} />
            <span className="text-[10px] font-mono font-semibold tracking-[0.26em] uppercase text-muted">
              OFFGRID GCS V1.1
            </span>
            <div className="w-8 h-px" style={{ background: 'linear-gradient(90deg, #0D9488, transparent)' }} />
          </div>

          <h1
            className="text-4xl font-bold tracking-tight uppercase text-[#0F172A]"
            style={{ letterSpacing: '-0.02em' }}
          >
            OFFGRID GCS
          </h1>

          <p
            className="text-xs font-mono font-semibold tracking-[0.18em] uppercase"
            style={{ color: '#0D9488' }}
          >
            AUTONOMOUS GPS-DENIED SEARCH &amp; RESCUE MISSION CONTROL
          </p>
        </div>

        {/* ── Environment cards ── */}
        <div className="w-full grid grid-cols-1 md:grid-cols-2 gap-5">
          <EnvironmentCard
            title="SIMULATION"
            subtitle="Operating Environment"
            description="Connect to Gazebo + PX4 SITL autonomous indoor simulation. Full robotics stack with 2D/3D map, live charts, and survivor detection."
            tags={['GAZEBO', 'PX4 SITL', 'ROS NOETIC', 'FAST-LIO2', 'FUEL']}
            statusItems={[
              { ok: backendUp, label: backendUp ? 'BACKEND ONLINE' : 'BACKEND OFFLINE' },
              {
                ok: simRunning || simAvailable,
                warn: backendUp && !simAvailable,
                label: simRunning ? 'SIMULATION RUNNING' : simAvailable ? 'SIM RUNTIME READY' : 'ROS / DOCKER HOST NEEDED',
              },
            ]}
            buttonLabel="OPEN SIMULATION GCS"
            buttonColor="cyan"
            icon={<Monitor size={22} color="#0D9488" />}
            route="/simulation"
            accentColor="#0D9488"
            borderColor="#E2E8F0"
            shortcut="1"
          />

          <EnvironmentCard
            title="REAL HARDWARE"
            subtitle="Operating Environment"
            description="Connect to the physical autonomous SAR drone over Wi-Fi ROS and/or MAVLink telemetry radio with live RTSP + YOLO26s vision."
            tags={['PX4', 'JETSON ORIN', 'MAVLINK RADIO', 'RTSP + YOLO', 'NO GPS']}
            statusItems={[
              { ok: hwConnected, label: hwConnected ? 'DRONE CONNECTED' : 'DRONE STANDBY' },
              { ok: backendUp, warn: !backendUp, label: `TARGET ${jetsonTarget}` },
            ]}
            buttonLabel="OPEN HARDWARE GCS"
            buttonColor="amber"
            icon={<Radio size={22} color="#D97706" />}
            route="/hardware"
            accentColor="#D97706"
            borderColor="#E2E8F0"
            shortcut="2"
          />
        </div>

        {/* ── Footer info bar ── */}
        <div
          className="w-full flex flex-wrap items-center justify-between gap-3 px-5 py-2.5 rounded-xl bg-white border border-[#E2E8F0]"
          style={{ boxShadow: '0 1px 3px rgba(15, 23, 42, 0.06)' }}
        >
          <div className="flex flex-wrap items-center gap-5">
            <div className="flex items-center gap-2 text-[10px] font-mono text-[#475569] uppercase tracking-wider">
              <span className={`status-dot ${backendUp ? 'online' : 'offline'}`} />
              API {backendUp ? API_BASE.replace(/^https?:\/\//, '') : 'DISCONNECTED'}
            </div>
            <div className="flex items-center gap-2 text-[10px] font-mono text-[#475569] uppercase tracking-wider">
              <Activity size={10} />
              GPS-DENIED NAVIGATION
            </div>
            <div className="flex items-center gap-2 text-[10px] font-mono text-[#475569] uppercase tracking-wider">
              <Cpu size={10} />
              JETSON ORIN + PX4
            </div>
            <div className="flex items-center gap-2 text-[10px] font-mono text-[#475569] uppercase tracking-wider">
              <Wifi size={10} />
              5 GHZ WI-FI + RADIO
            </div>
          </div>
          <div className="text-[10px] font-mono text-muted tracking-wider uppercase">
            OFFGRID GCS v1.1.0
          </div>
        </div>
      </div>
    </div>
  );
}

import { memo, useEffect, useRef, useState } from 'react';
import { motion, AnimatePresence } from 'motion/react';
import {
  Activity, Battery, Bell, ChevronDown, Compass, Layers, Radio,
  Settings as SettingsIcon, ShieldAlert, Navigation, Waypoints, Wifi, LineChart,
} from 'lucide-react';
import { BatteryBar, SystemHealthRow, type PendingConfirmation } from '@/components/shared';
import { WallClearancePanel } from '@/components/shared/WallClearancePanel';
import type { CockpitView, DataSource } from './cockpitTypes';
import type {
  DroneState, MissionEvent, MissionState, SystemHealth, WallClearance,
} from '@/types';
import type { HardwareLinks, OnboardStatus } from '@/store';

interface TopBarProps {
  view: CockpitView;
  onChangeView: (v: CockpitView) => void;
  source: DataSource;
  drone: DroneState;
  health: SystemHealth;
  missionState: MissionState;
  clearance: WallClearance | null;
  clearanceMin: number | null;
  events: MissionEvent[];
  simState?: string;
  simAvailable?: boolean;
  hwState?: string;
  links?: HardwareLinks;
  armed?: boolean;
  onboard?: OnboardStatus | null;
  logsOpen: boolean;
  onToggleLogs: () => void;
  onRequestConfirm: (c: PendingConfirmation) => void;
  onEmergencyStop: () => void;
  onOpenConnect: () => void;
  onDisconnectHw?: () => void;
  onSimControl?: (action: 'start' | 'pause' | 'reset') => void;
  onNotice?: (msg: string) => void;
}

type PopoverKey = 'status' | 'mode' | 'vio' | 'alt' | 'link' | 'bat' | null;

const VIEW_TABS: { id: CockpitView; label: string; icon: React.ReactNode }[] = [
  { id: 'fly',      label: 'Fly',      icon: <Navigation size={13} /> },
  { id: 'plan',     label: 'Plan',     icon: <Waypoints size={13} /> },
  { id: 'analyze',  label: 'Analyze',  icon: <LineChart size={13} /> },
  { id: 'settings', label: 'Settings', icon: <SettingsIcon size={13} /> },
];

export const TopBar = memo(function TopBar({
  view,
  onChangeView,
  source,
  drone,
  health,
  missionState,
  clearance,
  clearanceMin,
  events,
  simState = 'STOPPED',
  hwState = 'DISCONNECTED',
  links,
  armed = false,
  onboard,
  logsOpen,
  onToggleLogs,
  onRequestConfirm,
  onEmergencyStop,
  onOpenConnect,
  onDisconnectHw,
  onSimControl,
  onNotice,
}: TopBarProps) {
  const [openMenu, setOpenMenu] = useState<PopoverKey>(null);
  const [estopHoldPct, setEstopHoldPct] = useState(0);
  const holdTimerRef = useRef<number | null>(null);
  const barRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const onDown = (e: MouseEvent) => {
      if (barRef.current && !barRef.current.contains(e.target as Node)) {
        setOpenMenu(null);
      }
    };
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setOpenMenu(null);
    };
    window.addEventListener('mousedown', onDown);
    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('mousedown', onDown);
      window.removeEventListener('keydown', onKey);
    };
  }, []);

  const stopHoldTimer = () => {
    if (holdTimerRef.current !== null) {
      window.clearInterval(holdTimerRef.current);
      holdTimerRef.current = null;
    }
    setEstopHoldPct(0);
  };

  const startHoldEstop = () => {
    stopHoldTimer();
    const start = performance.now();
    holdTimerRef.current = window.setInterval(() => {
      const elapsed = performance.now() - start;
      const pct = Math.min(100, (elapsed / 1100) * 100);
      setEstopHoldPct(pct);
      if (pct >= 100) {
        stopHoldTimer();
        setOpenMenu(null);
        onEmergencyStop();
      }
    }, 30);
  };

  const isHw = source === 'hardware';
  const isLinked = isHw ? hwState === 'CONNECTED' : simState === 'RUNNING' || simState === 'STARTING';
  const isFlying = isHw ? armed : (simState === 'RUNNING' && missionState !== 'IDLE' && missionState !== 'COMPLETE');
  const isReady = isHw ? Boolean(isLinked && onboard?.ready) : simState === 'RUNNING';
  const isAborted = missionState === 'ABORT';

  const statusPill = isAborted
    ? { label: 'ABORT ACTIVE', color: '#DC2626', text: '#B91C1C', bg: 'rgba(220, 38, 38, 0.12)' }
    : isFlying
    ? { label: 'FLYING / ARMED', color: '#0D9488', text: '#0F766E', bg: 'rgba(13, 148, 136, 0.12)' }
    : isReady
    ? { label: 'READY TO FLY', color: '#059669', text: '#047857', bg: 'rgba(5, 150, 105, 0.12)' }
    : {
        label: isHw
          ? (hwState === 'CONNECTING' ? 'LINKING...' : isLinked ? 'NOT READY' : 'NOT CONNECTED')
          : (simState === 'PAUSED' ? 'SIM PAUSED' : 'NOT READY'),
        color: '#D97706',
        text: '#B45309',
        bg: 'rgba(217, 119, 6, 0.12)',
      };

  const vioOk = health.fastlio2?.status === 'TRACKING' || health.fastlio2?.status === 'ONLINE';
  const vioDegraded = health.fastlio2?.status === 'DEGRADED' || health.imu?.status === 'ONLINE';
  const vioColor = !isLinked ? '#64748B' : vioOk ? '#059669' : vioDegraded ? '#D97706' : '#DC2626';
  const vioText = !isLinked ? 'VIO STANDBY' : vioOk ? 'VIO LOCK' : health.fastlio2?.status ?? 'VIO';

  const altStr = drone.position.z !== null ? `${drone.position.z.toFixed(2)}m` : '--m';
  const altColor = drone.position.z !== null ? '#0D9488' : '#64748B';

  const rssiVal = links?.rssi?.rssi;
  const linkColor = isLinked ? '#059669' : (isHw && hwState === 'DEGRADED') ? '#D97706' : '#64748B';
  const linkLabel = isHw
    ? (rssiVal !== undefined ? `RSSI ${rssiVal}` : links?.ros === 'CONNECTED' ? 'WI-FI UP' : links?.radio === 'CONNECTED' ? 'RADIO UP' : 'LINK OFF')
    : (simState === 'RUNNING' ? 'ROS ACTIVE' : 'SIM OFF');

  const batPct = drone.battery.percentage;
  const batV = drone.battery.voltage;
  const batColor = batPct === null ? '#64748B' : batPct > 50 ? '#059669' : batPct > 20 ? '#D97706' : '#DC2626';
  const batLabel = batPct !== null
    ? `${batPct.toFixed(0)}%${batV !== null ? ` · ${batV.toFixed(1)}V` : ''}`
    : '--%';

  const alertCount = events.filter((e) => e.level === 'WARN' || e.level === 'ERROR').length;

  const pillBtn = (key: PopoverKey) =>
    `no-drag relative flex items-center gap-1.5 px-2.5 py-1 rounded-md text-[10px] font-mono transition-colors border ${
      openMenu === key ? 'border-[#CBD5E1] bg-[#EEF2F6]' : 'border-[#E2E8F0] hover:bg-[#F8FAFC] bg-white'
    }`;

  const toggle = (key: PopoverKey) => setOpenMenu((cur) => (cur === key ? null : key));

  return (
    <header
      ref={barRef}
      className="app-drag relative z-40 h-[44px] pl-3 flex items-center justify-between gap-2 border-b select-none shrink-0"
      style={{
        background: '#FFFFFF',
        borderColor: '#E2E8F0',
        paddingRight: '144px',
      }}
    >
      {/* ── LEFT: Brand + 4-View Switcher + Flight Status Pill ── */}
      <div className="flex items-center gap-2.5 min-w-0">
        <div className="flex items-center gap-2 pr-2.5 border-r" style={{ borderColor: '#E2E8F0' }}>
          <div className="w-6 h-6 rounded-md flex items-center justify-center" style={{ background: 'rgba(13,148,136,0.10)', border: '1px solid rgba(13,148,136,0.35)' }}>
            <Compass size={14} color="#0D9488" />
          </div>
          <span className="hidden xl:inline text-[11px] font-mono font-bold tracking-[0.14em] text-[#0F172A] uppercase">
            OFFGRID GCS
          </span>
        </div>

        {/* 4 Top-Level Views */}
        <nav className="no-drag flex items-center gap-0.5 p-0.5 rounded-md border" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
          {VIEW_TABS.map((t) => {
            const active = view === t.id;
            return (
              <button
                key={t.id}
                type="button"
                onClick={() => onChangeView(t.id)}
                className="flex items-center gap-1.5 px-2.5 py-1 rounded text-[11px] font-ui font-medium transition-colors"
                style={{
                  color: active ? '#0F172A' : '#64748B',
                  background: active ? '#FFFFFF' : 'transparent',
                  boxShadow: active ? '0 1px 2px rgba(15, 23, 42, 0.06), inset 0 0 0 1px #E2E8F0' : undefined,
                  fontWeight: active ? 600 : 500,
                }}
              >
                <span style={{ color: active ? '#0D9488' : '#64748B' }}>{t.icon}</span>
                <span>{t.label}</span>
              </button>
            );
          })}
        </nav>

        {/* Flight Status Pill Dropdown */}
        <div className="no-drag relative">
          <button
            type="button"
            onClick={() => toggle('status')}
            className="flex items-center gap-1.5 px-2.5 py-1 rounded-full text-[10px] font-mono font-bold tracking-wider uppercase transition-all"
            style={{
              background: statusPill.bg,
              color: statusPill.text,
              border: `1px solid ${statusPill.color}44`,
            }}
          >
            <span className="w-1.5 h-1.5 rounded-full" style={{ background: statusPill.color }} />
            <span>{statusPill.label}</span>
            <ChevronDown size={11} />
          </button>

          <AnimatePresence>
            {openMenu === 'status' && (
              <motion.div
                initial={{ opacity: 0, y: 6 }}
                animate={{ opacity: 1, y: 0 }}
                exit={{ opacity: 0, y: 6 }}
                transition={{ duration: 0.14 }}
                className="glass-panel no-drag absolute left-0 top-9 w-72 rounded-lg p-3 z-50 space-y-2.5"
              >
                <div className="flex items-center justify-between text-[10px] font-mono">
                  <span className="text-muted uppercase font-semibold">VEHICLE READINESS</span>
                  <span className="font-bold" style={{ color: statusPill.text }}>{statusPill.label}</span>
                </div>
                <div className="p-2 rounded text-[10px] font-mono text-[#475569] leading-snug border" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
                  {isHw
                    ? onboard?.reason || (isLinked ? 'Connected to vehicle' : 'Connect via Wi-Fi ROS or Telemetry Radio to arm and fly.')
                    : (simState === 'RUNNING' ? 'Simulation flight stack active.' : 'Simulation stopped. Start stack in Left Rail or switch to Hardware.')}
                </div>

                <div className="grid grid-cols-2 gap-1.5">
                  {isHw ? (
                    <>
                      <button
                        type="button"
                        onClick={() => {
                          setOpenMenu(null);
                          if (!isLinked) onOpenConnect();
                          else onRequestConfirm({
                            id: 'arm-takeoff',
                            label: 'ARM & TAKEOFF MISSION',
                            detail: 'Runs onboard preflight checks -> AUTO.TAKEOFF -> OFFBOARD',
                            severity: 'nav',
                            onConfirm: () => onNotice?.('Trigger takeoff from Left Rail once onboard commander reports READY.'),
                          });
                        }}
                        className="px-2 py-1.5 rounded text-[10px] font-mono font-bold uppercase border text-center"
                        style={{ borderColor: 'rgba(5,150,105,0.4)', background: 'rgba(5,150,105,0.10)', color: '#047857' }}
                      >
                        {isLinked ? 'Arm / Check' : 'Connect'}
                      </button>
                      <button
                        type="button"
                        disabled={!isLinked}
                        onClick={() => { setOpenMenu(null); onDisconnectHw?.(); }}
                        className="px-2 py-1.5 rounded text-[10px] font-mono font-bold uppercase border text-center disabled:opacity-40"
                        style={{ borderColor: '#E2E8F0', background: '#F8FAFC', color: '#475569' }}
                      >
                        Disarm / Unlink
                      </button>
                    </>
                  ) : (
                    <>
                      <button
                        type="button"
                        onClick={() => { setOpenMenu(null); onSimControl?.('start'); }}
                        disabled={simState === 'RUNNING'}
                        className="px-2 py-1.5 rounded text-[10px] font-mono font-bold uppercase border disabled:opacity-40"
                        style={{ borderColor: 'rgba(5,150,105,0.4)', background: 'rgba(5,150,105,0.10)', color: '#047857' }}
                      >
                        Start Stack
                      </button>
                      <button
                        type="button"
                        onClick={() => { setOpenMenu(null); onSimControl?.('reset'); }}
                        className="px-2 py-1.5 rounded text-[10px] font-mono font-bold uppercase border"
                        style={{ borderColor: '#E2E8F0', background: '#F8FAFC', color: '#475569' }}
                      >
                        Disarm / Stop
                      </button>
                    </>
                  )}
                </div>

                {/* Hold-to-Confirm Emergency Stop */}
                <button
                  type="button"
                  onPointerDown={startHoldEstop}
                  onPointerUp={stopHoldTimer}
                  onPointerLeave={stopHoldTimer}
                  onPointerCancel={stopHoldTimer}
                  className="relative w-full h-9 rounded overflow-hidden border flex items-center justify-center gap-2 text-[10px] font-mono font-bold tracking-wider uppercase select-none cursor-pointer"
                  style={{ borderColor: 'rgba(220,38,38,0.45)', background: 'rgba(220,38,38,0.08)', color: '#DC2626' }}
                >
                  <div
                    className="absolute inset-y-0 left-0 pointer-events-none"
                    style={{ width: `${estopHoldPct}%`, background: 'rgba(220,38,38,0.22)' }}
                  />
                  <ShieldAlert size={13} className="relative z-10" />
                  <span className="relative z-10">
                    {estopHoldPct > 0 ? 'KEEP HOLDING FOR E-STOP...' : 'HOLD TO EMERGENCY STOP'}
                  </span>
                </button>
              </motion.div>
            )}
          </AnimatePresence>
        </div>
      </div>

      {/* ── CENTER: Source Badge + Flight Mode Dropdown ── */}
      <div className="no-drag relative flex items-center gap-1.5">
        <span
          className="px-2 py-0.5 rounded text-[9px] font-mono font-bold tracking-widest uppercase border"
          style={
            source === 'simulation'
              ? { borderColor: 'rgba(13,148,136,0.35)', background: 'rgba(13,148,136,0.10)', color: '#0D9488' }
              : { borderColor: 'rgba(217,119,6,0.35)', background: 'rgba(217,119,6,0.10)', color: '#B45309' }
          }
        >
          {source === 'simulation' ? 'SIM' : 'HW'}
        </span>

        <button
          type="button"
          onClick={() => toggle('mode')}
          className="flex items-center gap-1.5 px-3 py-1 rounded-md border text-[11px] font-mono font-semibold tracking-wider uppercase transition-colors hover:bg-[#F8FAFC]"
          style={{ borderColor: '#E2E8F0', background: '#FFFFFF', color: '#0F172A' }}
        >
          <span>{drone.mode && drone.mode !== '--' ? drone.mode : 'POSITION HOLD'}</span>
          <ChevronDown size={12} color="#64748B" />
        </button>

        <AnimatePresence>
          {openMenu === 'mode' && (
            <motion.div
              initial={{ opacity: 0, y: 6 }}
              animate={{ opacity: 1, y: 0 }}
              exit={{ opacity: 0, y: 6 }}
              transition={{ duration: 0.14 }}
              className="glass-panel no-drag absolute left-0 top-9 w-52 rounded-lg p-1.5 z-50 flex flex-col gap-0.5"
            >
              {[
                { id: 'POSCTL',   label: 'Position Hold', desc: 'VIO / optical-flow hover' },
                { id: 'OFFBOARD', label: 'Offboard',      desc: 'Autonomous FUEL / ROS' },
                { id: 'MANUAL',   label: 'Manual',        desc: 'Direct RC / IMU assist' },
                { id: 'LAND',     label: 'Land (AUTO)',   desc: 'Immediate vertical landing' },
              ].map((m) => (
                <button
                  key={m.id}
                  type="button"
                  onClick={() => {
                    setOpenMenu(null);
                    if (m.id === 'LAND') {
                      onRequestConfirm({
                        id: 'mode-land',
                        label: 'SWITCH TO AUTO.LAND',
                        detail: 'Commands PX4 vertical landing at current local XYZ',
                        severity: 'caution',
                        onConfirm: onEmergencyStop,
                      });
                    } else if (m.id === 'POSCTL' && source === 'simulation' && simState === 'RUNNING') {
                      onSimControl?.('pause');
                    } else {
                      onNotice?.(`Flight mode "${m.label}" is managed onboard by mission commander / PX4 (${drone.mode || 'STANDBY'}).`);
                    }
                  }}
                  className="flex flex-col items-start px-2.5 py-1.5 rounded text-left hover:bg-[#F8FAFC] transition-colors"
                >
                  <span className="text-[11px] font-mono font-semibold text-[#0F172A]">{m.label}</span>
                  <span className="text-[9px] font-mono text-muted">{m.desc}</span>
                </button>
              ))}
            </motion.div>
          )}
        </AnimatePresence>
      </div>

      {/* ── RIGHT: Clickable Status Indicators ── */}
      <div className="no-drag flex items-center gap-1.5">
        <div className="relative hidden md:block">
          <button type="button" onClick={() => toggle('vio')} className={pillBtn('vio')} title="VIO / Localization Health">
            <Activity size={11} color={vioColor} />
            <span className="font-semibold tabular-nums" style={{ color: vioColor }}>{vioText}</span>
          </button>
          <AnimatePresence>
            {openMenu === 'vio' && (
              <motion.div
                initial={{ opacity: 0, y: 6 }}
                animate={{ opacity: 1, y: 0 }}
                exit={{ opacity: 0, y: 6 }}
                className="glass-panel no-drag absolute right-0 top-9 w-64 rounded-lg p-3 z-50"
              >
                <div className="text-[10px] font-mono font-bold uppercase tracking-wider text-muted mb-2">
                  GPS-DENIED VIO / SLAM HEALTH
                </div>
                {(['fastlio2', 'imu', 'lidar', 'planner'] as const).map((k) => (
                  <SystemHealthRow key={k} subsystem={health[k]} />
                ))}
              </motion.div>
            )}
          </AnimatePresence>
        </div>

        <div className="relative hidden sm:block">
          <button type="button" onClick={() => toggle('alt')} className={pillBtn('alt')} title="Rangefinder / Local Altitude & Wall Clearance">
            <Layers size={11} color={altColor} />
            <span className="tabular-nums font-semibold text-[#0F172A]">{altStr}</span>
          </button>
          <AnimatePresence>
            {openMenu === 'alt' && (
              <motion.div
                initial={{ opacity: 0, y: 6 }}
                animate={{ opacity: 1, y: 0 }}
                exit={{ opacity: 0, y: 6 }}
                className="glass-panel no-drag absolute right-0 top-9 w-64 rounded-lg overflow-hidden z-50"
              >
                <WallClearancePanel clearance={clearance} minD={clearanceMin} />
              </motion.div>
            )}
          </AnimatePresence>
        </div>

        <div className="relative">
          <button type="button" onClick={() => toggle('link')} className={pillBtn('link')} title="Telemetry & ROS Link Health">
            {isHw ? <Radio size={11} color={linkColor} /> : <Wifi size={11} color={linkColor} />}
            <span className="tabular-nums font-semibold" style={{ color: linkColor }}>{linkLabel}</span>
          </button>
          <AnimatePresence>
            {openMenu === 'link' && (
              <motion.div
                initial={{ opacity: 0, y: 6 }}
                animate={{ opacity: 1, y: 0 }}
                exit={{ opacity: 0, y: 6 }}
                className="glass-panel no-drag absolute right-0 top-9 w-64 rounded-lg p-3 z-50 space-y-2 text-[10px] font-mono"
              >
                <div className="font-bold uppercase tracking-wider text-muted">LINK TELEMETRY</div>
                {isHw ? (
                  <>
                    <div className="flex justify-between"><span className="text-muted">Wi-Fi (ROS)</span><span className="text-[#0F172A] font-semibold">{links?.ros ?? 'OFF'}</span></div>
                    <div className="flex justify-between"><span className="text-muted">Radio (MAVLink)</span><span className="text-[#0F172A] font-semibold">{links?.radio ?? 'OFF'}</span></div>
                    <div className="flex justify-between"><span className="text-muted">RSSI</span><span className="text-[#0F172A] font-semibold">{links?.rssi ? `${links.rssi.rssi}/${links.rssi.remrssi}` : '--'}</span></div>
                    <button
                      type="button"
                      onClick={() => { setOpenMenu(null); onOpenConnect(); }}
                      className="w-full py-1.5 rounded border text-center font-bold uppercase"
                      style={{ borderColor: '#0D9488', background: 'rgba(13,148,136,0.10)', color: '#0D9488' }}
                    >
                      Configure Connections
                    </button>
                  </>
                ) : (
                  <>
                    <div className="flex justify-between"><span className="text-muted">ROS Bridge</span><span className="text-[#0F172A] font-semibold">{health.ros2?.status}</span></div>
                    <div className="flex justify-between"><span className="text-muted">PX4 SITL</span><span className="text-[#0F172A] font-semibold">{health.px4?.status}</span></div>
                    <button
                      type="button"
                      onClick={() => { setOpenMenu(null); onChangeView('settings'); }}
                      className="w-full py-1.5 rounded border text-center font-bold uppercase"
                      style={{ borderColor: '#E2E8F0', background: '#F8FAFC', color: '#475569' }}
                    >
                      Runtime Settings
                    </button>
                  </>
                )}
              </motion.div>
            )}
          </AnimatePresence>
        </div>

        <div className="relative">
          <button type="button" onClick={() => toggle('bat')} className={pillBtn('bat')} title="Battery Status">
            <Battery size={12} color={batColor} />
            <span className="tabular-nums font-semibold" style={{ color: batColor }}>{batLabel}</span>
          </button>
          <AnimatePresence>
            {openMenu === 'bat' && (
              <motion.div
                initial={{ opacity: 0, y: 6 }}
                animate={{ opacity: 1, y: 0 }}
                exit={{ opacity: 0, y: 6 }}
                className="glass-panel no-drag absolute right-0 top-9 w-56 rounded-lg p-3 z-50"
              >
                <BatteryBar percentage={drone.battery.percentage} voltage={drone.battery.voltage} current={drone.battery.current} />
              </motion.div>
            )}
          </AnimatePresence>
        </div>

        <button
          type="button"
          onClick={onToggleLogs}
          title="Toggle MAVLink / ROS Console & Logs"
          className={`no-drag relative flex items-center justify-center w-8 h-7 rounded-md border transition-colors ${
            logsOpen ? 'border-[#0D9488] bg-[#0D9488]/10 text-[#0D9488]' : 'border-[#E2E8F0] bg-white text-[#475569] hover:bg-[#F8FAFC]'
          }`}
        >
          <Bell size={13} />
          {alertCount > 0 && (
            <span
              className="absolute -top-1 -right-1 min-w-[14px] h-[14px] px-1 rounded-full text-[8px] font-mono font-bold flex items-center justify-center"
              style={{ background: '#D97706', color: '#FFFFFF' }}
            >
              {alertCount > 99 ? '99+' : alertCount}
            </span>
          )}
        </button>
      </div>
    </header>
  );
});

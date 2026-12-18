import { useState, useRef, useEffect, type ReactNode } from 'react';
import { useNavigate } from 'react-router-dom';
import {
  ChevronLeft, Radio, Activity, ShieldAlert, Wifi,
  AlertOctagon, Loader2, PowerOff, MousePointer, RotateCcw,
  PlaneTakeoff, PlaneLanding, CheckCircle2, XCircle, Radio as RadioIcon,
  Layers, Box,
} from 'lucide-react';
import { useHardwareStore, type OnboardAction } from '@/store';
import { useHardwareBackend } from '@/hooks/useHardwareBackend';
import { OccupancyGridMap } from '@/components/map/OccupancyGridMap';
import { Sim3DView } from '@/components/simulation/Sim3DView';
import { CameraView, type CameraStatus } from '@/components/camera/CameraView';
import {
  SystemHealthRow, TelemetryValue, PanelHeader,
  MissionStateTracker, EventTimeline, BatteryBar, TopBarBadge,
  AttitudeHUD, TelemetryCharts,
} from '@/components/shared';
import { ResizeDivider } from '@/components/shared/ResizeDivider';
import { WallClearancePanel } from '@/components/shared/WallClearancePanel';
import { useResizableLayout } from '@/hooks/useResizableLayout';
import { ConnectDroneModal } from '@/components/hardware/ConnectDroneModal';
import { useAirMouse } from '@/hooks/useAirMouse';
import { AirMouseOverlay } from '@/components/airmouse/AirMouseOverlay';
import { AirMouseDashboard } from '@/components/airmouse/AirMouseDashboard';

// ─── Hardware Actions: TAKEOFF / LAND / EMERGENCY ABORT ────────

/** Two presses within 3 s, like the EMERGENCY ABORT: nothing reaches the drone on one click. */
function useConfirmPress(onConfirm: () => void) {
  const [primed, setPrimed] = useState(false);
  const [countdown, setCountdown] = useState(0);
  const intervalRef = useRef<ReturnType<typeof setInterval> | undefined>(undefined);

  useEffect(() => () => clearInterval(intervalRef.current), []);

  const press = () => {
    if (!primed) {
      setPrimed(true);
      setCountdown(3);
      clearInterval(intervalRef.current);
      intervalRef.current = setInterval(() => {
        setCountdown(c => {
          if (c <= 1) { clearInterval(intervalRef.current); setPrimed(false); return 0; }
          return c - 1;
        });
      }, 1000);
      return;
    }
    clearInterval(intervalRef.current);
    setPrimed(false);
    onConfirm();
  };
  return { primed, countdown, press };
}

interface CommandButtonProps {
  label: string;
  confirmLabel: string;
  icon: ReactNode;
  color: string;
  disabled: boolean;
  pending: boolean;
  title?: string;
  onConfirm: () => void;
  large?: boolean;
}

function CommandButton({ label, confirmLabel, icon, color, disabled, pending, title, onConfirm, large }: CommandButtonProps) {
  const { primed, countdown, press } = useConfirmPress(onConfirm);
  return (
    <button
      onClick={press}
      disabled={disabled || pending}
      title={title}
      className={`w-full flex items-center justify-center gap-2 ${large ? 'py-2.5 text-[11px]' : 'py-2 text-[10px]'} font-mono font-bold tracking-widest uppercase transition-all duration-150 disabled:cursor-not-allowed`}
      style={disabled ? {
        background: '#111113', border: '2px solid #27272A', color: '#52525B',
      } : primed ? {
        background: color, border: `2px solid ${color}`, color: '#09090B', boxShadow: `0 0 20px ${color}99`,
      } : {
        background: `${color}14`, border: `2px solid ${color}`, color,
      }}
    >
      {pending ? <Loader2 size={13} className="animate-spin" /> : icon}
      {pending ? 'SENDING…' : primed ? `${confirmLabel} (${countdown})` : label}
    </button>
  );
}

function HardwareControls() {
  const hwState             = useHardwareStore(s => s.hwConnectionState);
  const connError           = useHardwareStore(s => s.connectionError);
  const disconnectDrone     = useHardwareStore(s => s.disconnectDrone);
  const triggerAbort        = useHardwareStore(s => s.triggerEmergencyAbort);
  const aborted             = useHardwareStore(s => s.emergencyAborted);
  const setConnectModalOpen = useHardwareStore(s => s.setConnectModalOpen);
  const onboard             = useHardwareStore(s => s.onboard);
  const sendCommand         = useHardwareStore(s => s.sendCommand);
  const pending             = useHardwareStore(s => s.commandPending);
  const lastCommand         = useHardwareStore(s => s.lastCommand);
  const fcuArmed            = useHardwareStore(s => s.armed);
  const links               = useHardwareStore(s => s.links);

  // Show the commander's answer for a while after each command.
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const t = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(t);
  }, []);
  const showResult = lastCommand && now - lastCommand.timestamp < 15000;

  // If drone is disconnected or failed: show Connect button
  if (hwState === 'DISCONNECTED' || hwState === 'ERROR') {
    return (
      <div className="flex flex-col gap-2">
        {hwState === 'ERROR' && connError && (
          <div
            className="p-2 border text-[9px] font-mono leading-tight cursor-pointer hover:opacity-90"
            style={{ background: '#1c050a', borderColor: '#FF003C', color: '#FF003C' }}
            onClick={() => setConnectModalOpen(true)}
          >
            <div className="flex items-center gap-1 font-bold mb-1">
              <AlertOctagon size={11} /> CONNECTION FAILED
            </div>
            <p className="text-muted">{connError}</p>
          </div>
        )}

        <button
          onClick={() => setConnectModalOpen(true)}
          className="w-full flex items-center justify-center gap-2 py-3 text-xs font-mono font-bold tracking-[0.15em] uppercase transition-all duration-200 group"
          style={{
            background: 'linear-gradient(135deg, rgba(255,176,0,0.15), rgba(255,176,0,0.25))',
            border: '1px solid #FFB000',
            color: '#FFB000',
            boxShadow: '0 0 16px rgba(255,176,0,0.25)',
          }}
        >
          <Wifi size={14} className="group-hover:scale-110 transition-transform" />
          {hwState === 'ERROR' ? 'RETRY DRONE CONNECTION' : 'CONNECT DRONE'}
        </button>
      </div>
    );
  }

  // If connecting: show loading state
  if (hwState === 'CONNECTING') {
    return (
      <div
        className="w-full flex items-center justify-center gap-2.5 py-3 text-xs font-mono font-bold tracking-[0.15em] uppercase"
        style={{ background: '#18181B', border: '1px solid #FFB000', color: '#FFB000' }}
      >
        <Loader2 size={14} className="animate-spin" />
        CONNECTING TO DRONE...
      </div>
    );
  }

  const linkOk = hwState === 'CONNECTED';
  const ready = linkOk && !!onboard?.ready && !onboard?.busy;
  const failed = (onboard?.checks ?? []).filter(c => !c.ok);
  const send = (a: OnboardAction) => () => { void sendCommand(a); };

  // Connected: readiness, TAKEOFF / LAND / ABORT, Disconnect
  return (
    <div className="flex flex-col gap-2">
      {hwState === 'DEGRADED' && (
        <div className="flex items-center gap-1.5 p-1.5 text-[9px] font-mono font-bold tracking-wider uppercase"
          style={{ background: '#1c0d05', border: '1px solid #FF5500', color: '#FF5500' }}>
          <AlertOctagon size={11} /> LINK DEGRADED — NO DATA
        </div>
      )}
      {links.radio === 'CONNECTED' && links.ros !== 'CONNECTED' && (
        <div className="p-1.5 text-[9px] font-mono leading-snug"
          style={{ background: '#0d1418', border: '1px solid #00F0FF', color: '#00F0FF' }}>
          <div className="flex items-center gap-1.5 font-bold tracking-wider uppercase">
            <RadioIcon size={11} /> RADIO ONLY
          </div>
          <div className="text-muted mt-0.5">
            No map, camera or check list. LAND works through PX4; TAKEOFF and ABORT need the
            commander&apos;s radio commands on.
          </div>
        </div>
      )}

      {/* Readiness summary (full list: TELEMETRY tab) */}
      <div className="p-2 border text-[9px] font-mono leading-snug"
        style={{
          background: ready ? 'rgba(0,255,65,0.06)' : '#141416',
          borderColor: ready ? 'rgba(0,255,65,0.45)' : fcuArmed ? '#27272A' : 'rgba(255,85,0,0.45)',
        }}>
        <div className="flex items-center gap-1.5 font-bold tracking-wider uppercase"
          style={{ color: fcuArmed ? '#00F0FF' : ready ? '#00FF41' : onboard ? '#FF5500' : '#71717A' }}>
          {fcuArmed ? <Activity size={11} /> : ready ? <CheckCircle2 size={11} /> : <XCircle size={11} />}
          {fcuArmed ? `IN FLIGHT — ${onboard?.mission_phase ?? ''}` :
           onboard?.busy ? 'TAKEOFF SEQUENCE RUNNING' :
           ready ? 'READY FOR TAKEOFF' : onboard ? `NOT READY — ${failed.length} CHECK${failed.length === 1 ? '' : 'S'}` :
           'NO ONBOARD COMMANDER'}
        </div>
        {!fcuArmed && !ready && (
          <div className="mt-1 text-muted break-words">
            {onboard ? (failed[0]?.detail || onboard.reason) : 'Waiting for /nidar/onboard/status from the Jetson'}
          </div>
        )}
      </div>

      <CommandButton
        label="TAKEOFF" confirmLabel="CONFIRM TAKEOFF" icon={<PlaneTakeoff size={13} />} color="#00FF41"
        disabled={!ready || fcuArmed} pending={pending === 'takeoff'} onConfirm={send('takeoff')} large
        title="Onboard commander: pre-flight checks, AUTO.TAKEOFF → arm → OFFBOARD; then the mission tree flies the mission"
      />
      <CommandButton
        label="LAND NOW" confirmLabel="CONFIRM LAND" icon={<PlaneLanding size={13} />} color="#FFB000"
        disabled={!linkOk || !fcuArmed} pending={pending === 'land'} onConfirm={send('land')}
        title="PX4 AUTO.LAND where the drone is (bypasses the mission tree)"
      />

      {aborted ? (
        <div
          className="flex items-center justify-center gap-2 py-2 text-[11px] font-mono font-bold tracking-widest uppercase animate-pulse"
          style={{ background: '#1a0008', border: '2px solid #FF003C', color: '#FF003C' }}
        >
          <ShieldAlert size={14} />ABORT ACTIVE
        </div>
      ) : (
        <CommandButton
          label="EMERGENCY ABORT" confirmLabel="CONFIRM ABORT" icon={<ShieldAlert size={14} />} color="#FF003C"
          disabled={!linkOk} pending={pending === 'abort'} onConfirm={triggerAbort} large
          title="Mission tree brakes and lands in place; PX4 AUTO.LAND if the tree does not take it"
        />
      )}

      {showResult && lastCommand && (
        <div className="p-1.5 border text-[9px] font-mono leading-snug break-words"
          style={{
            borderColor: lastCommand.ok ? 'rgba(0,255,65,0.4)' : 'rgba(255,0,60,0.5)',
            color: lastCommand.ok ? '#00FF41' : '#FF003C',
            background: '#111113',
          }}>
          <span className="font-bold uppercase">{lastCommand.action} {lastCommand.ok ? 'ACCEPTED' : 'REFUSED'}:</span>{' '}
          <span className="text-muted">{lastCommand.detail}</span>
        </div>
      )}

      <button
        onClick={() => { void disconnectDrone(); }}
        className="w-full flex items-center justify-center gap-1.5 py-1.5 text-[9px] font-mono tracking-wider uppercase border text-muted hover:text-red hover:border-red transition-colors"
        style={{ borderColor: '#27272A', background: 'transparent' }}
        title="Close the GCS link. The drone's onboard stack (and a flight in progress) keeps running."
      >
        <PowerOff size={11} />
        DISCONNECT
      </button>
    </div>
  );
}

// ─── Pre-flight checklist (onboard commander) ──────────────────

function PreflightChecklist() {
  const hwState = useHardwareStore(s => s.hwConnectionState);
  const onboard = useHardwareStore(s => s.onboard);
  const linked = hwState === 'CONNECTED' || hwState === 'DEGRADED';
  const checks = linked ? (onboard?.checks ?? []) : [];
  const nOk = checks.filter(c => c.ok).length;

  return (
    <div style={{ borderBottom: '1px solid #27272A' }}>
      <PanelHeader
        title="PRE-FLIGHT CHECKS"
        accent={!onboard || !linked ? '#A1A1AA' : onboard.ready ? '#00FF41' : '#FF5500'}
        right={checks.length > 0 ? (
          <span className="text-[10px] font-mono" style={{ color: nOk === checks.length ? '#00FF41' : '#FF5500' }}>
            {nOk}/{checks.length}
          </span>
        ) : undefined}
      />
      <div className="px-3 py-1.5">
        {checks.length === 0 ? (
          linked && onboard ? (
            // Radio only: the commander's one-line summary ("NIDAR RDY"), not the list.
            <div className="py-1 text-[10px] font-mono">
              <div className="flex items-center gap-1.5">
                {onboard.ready ? <CheckCircle2 size={10} color="#00FF41" /> : <XCircle size={10} color="#FF003C" />}
                <span style={{ color: '#E4E4E7' }}>{onboard.ready ? 'All checks pass' : 'Not ready'}</span>
              </div>
              {!onboard.ready && onboard.reason && (
                <div className="pl-4 text-[8px] text-disabled leading-snug break-words">{onboard.reason}</div>
              )}
              <div className="pl-4 text-[8px] text-disabled mt-0.5">Summary over the radio; the full list needs the Wi-Fi link.</div>
            </div>
          ) : (
            <p className="text-[9px] font-mono text-disabled leading-snug py-1">
              {linked ? 'Waiting for the onboard commander (/nidar/onboard/status, or NIDAR RDY over the radio)' : 'Awaiting real drone connection'}
            </p>
          )
        ) : checks.map(c => (
          <div key={c.id} className="py-0.5">
            <div className="flex items-center gap-1.5 text-[10px] font-mono">
              {c.ok ? <CheckCircle2 size={10} color="#00FF41" className="shrink-0" />
                    : <XCircle size={10} color="#FF003C" className="shrink-0" />}
              <span style={{ color: c.ok ? '#A1A1AA' : '#E4E4E7' }}>{c.label}</span>
            </div>
            {!c.ok && c.detail && (
              <div className="pl-4 text-[8px] font-mono text-disabled leading-snug break-words">{c.detail}</div>
            )}
          </div>
        ))}
      </div>
    </div>
  );
}

// ─── Survivor Panel ────────────────────────────────────────────

function SurvivorPanel() {
  const hwState   = useHardwareStore(s => s.hwConnectionState);
  const survivors = useHardwareStore(s => s.survivors);
  const isConnected = hwState === 'CONNECTED';

  return (
    <div className="flex flex-col h-full overflow-hidden">
      <PanelHeader
        title="SURVIVORS"
        accent={isConnected ? '#00FF41' : '#A1A1AA'}
        right={
          <div className="flex items-center gap-1 text-[10px] font-mono" style={{ color: isConnected ? '#00FF41' : '#52525B' }}>
            <span className="font-bold">{String(survivors.length).padStart(2, '0')}</span>
            <span className="text-muted"> / 06</span>
          </div>
        }
      />
      <div className="flex-1 overflow-y-auto" style={{ scrollbarWidth: 'thin' }}>
        {!isConnected ? (
          <div className="flex flex-col items-center justify-center h-28 text-center p-4">
            <span className="text-[10px] font-mono tracking-widest text-disabled uppercase">
              NO DATA
            </span>
            <span className="text-[8px] font-mono text-disabled uppercase mt-1">
              HARDWARE DISCONNECTED
            </span>
          </div>
        ) : survivors.length === 0 ? (
          <div className="flex items-center justify-center h-20 text-[10px] font-mono text-disabled uppercase tracking-wider">
            NO SURVIVORS DETECTED
          </div>
        ) : (
          survivors.map(s => {
            const confColor = s.confidence >= 90 ? '#00FF41' : s.confidence >= 70 ? '#FFB000' : '#FF5500';
            return (
              <div key={s.id} className="px-3 py-2 border-b" style={{ borderColor: '#1c1c1e' }}>
                <div className="flex items-center justify-between mb-1">
                  <span className="text-[10px] font-mono font-bold tracking-wider" style={{ color: '#00FF41' }}>
                    SURVIVOR #{String(s.id).padStart(2, '0')}
                  </span>
                  <span className="text-[9px] font-mono px-1.5 py-0.5"
                    style={{ background: 'rgba(0,255,65,0.1)', color: '#00FF41', border: '1px solid rgba(0,255,65,0.3)' }}>
                    {s.status}
                  </span>
                </div>
                <div className="flex gap-4">
                  <div>
                    <div className="text-[8px] font-mono text-disabled uppercase tracking-wider">GRID</div>
                    <div className="text-[11px] font-mono font-bold" style={{ color: '#00F0FF' }}>{s.gridLabel}</div>
                  </div>
                  <div>
                    <div className="text-[8px] font-mono text-disabled uppercase tracking-wider">CONF</div>
                    <div className="text-[11px] font-mono font-bold" style={{ color: confColor }}>
                      {s.confidence.toFixed(1)}%
                    </div>
                  </div>
                </div>
                <div className="mt-1 text-[8px] font-mono text-disabled">
                  X:{s.position.x !== null ? s.position.x.toFixed(2) : '--'} Y:{s.position.y !== null ? s.position.y.toFixed(2) : '--'} Z:{s.position.z !== null ? s.position.z.toFixed(2) : '--'}
                </div>
                <div className="mt-1.5 h-1 w-full rounded-sm overflow-hidden" style={{ background: '#27272A' }}>
                  <div className="h-full" style={{ width: `${s.confidence}%`, background: confColor }} />
                </div>
              </div>
            );
          })
        )}
      </div>
    </div>
  );
}

// ─── Real Telemetry Panel ─────────────────────────────────────

function HardwareTelemetryPanel() {
  const hwState = useHardwareStore(s => s.hwConnectionState);
  const isConnected = hwState === 'CONNECTED';
  const clearance    = useHardwareStore(s => s.clearance);
  const clearanceMin = useHardwareStore(s => s.clearanceMin);

  const px = useHardwareStore(s => s.drone.position.x);
  const py = useHardwareStore(s => s.drone.position.y);
  const pz = useHardwareStore(s => s.drone.position.z);
  const vx = useHardwareStore(s => s.drone.velocity.x);
  const vy = useHardwareStore(s => s.drone.velocity.y);
  const vz = useHardwareStore(s => s.drone.velocity.z);
  const roll  = useHardwareStore(s => s.drone.attitude.roll);
  const pitch = useHardwareStore(s => s.drone.attitude.pitch);
  const yaw   = useHardwareStore(s => s.drone.attitude.yaw);
  const batPct = useHardwareStore(s => s.drone.battery.percentage);
  const batV   = useHardwareStore(s => s.drone.battery.voltage);
  const batA   = useHardwareStore(s => s.drone.battery.current);
  const mState  = useHardwareStore(s => s.missionState);
  const phases  = useHardwareStore(s => s.missionPhases);
  const timer   = useHardwareStore(s => s.missionTimer);
  const health  = useHardwareStore(s => s.health);
  const autonomy = useHardwareStore(s => s.autonomy);

  const mins = Math.floor(timer / 60).toString().padStart(2, '0');
  const secs = (timer % 60).toString().padStart(2, '0');

  // Formatters with strict disconnected fallback
  const fmtPos = (v: number | null) => (isConnected && v !== null ? (v >= 0 ? `+${v.toFixed(2)}` : v.toFixed(2)) : '--');
  const fmtAtt = (v: number | null) => (isConnected && v !== null ? (v * 180 / Math.PI).toFixed(1) : '--');
  const fmtVel = (v: number | null) => (isConnected && v !== null ? v.toFixed(2) : '--');

  return (
    <div className="flex flex-col h-full overflow-y-auto" style={{ scrollbarWidth: 'thin' }}>
      <AttitudeHUD
        attitude={isConnected ? { roll, pitch, yaw } : { roll: null, pitch: null, yaw: null }}
        position={isConnected ? { x: px, y: py, z: pz } : { x: null, y: null, z: null }}
        velocity={isConnected ? { x: vx, y: vy, z: vz } : { x: null, y: null, z: null }}
        accent="#FFB000"
      />
      <PreflightChecklist />

      {/* Mission State */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <PanelHeader title="MISSION" accent="#FFB000" />
        <div className="px-3 py-2">
          <TelemetryValue label="STATE"   value={isConnected ? mState : '--'} color="#FFB000" />
          <TelemetryValue label="ELAPSED" value={isConnected ? `${mins}:${secs}` : '--:--'} color="#00F0FF" />
        </div>
        <div className="px-3 pb-3">
          <MissionStateTracker phases={phases} current={isConnected ? mState : 'IDLE'} />
        </div>
      </div>

      {/* Position (Local XYZ) */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <PanelHeader title="POSITION  (LOCAL XYZ)" accent="#00F0FF" />
        <div className="px-3 py-2">
          <TelemetryValue label="X" value={fmtPos(px)} unit={isConnected && px !== null ? 'm' : undefined} color="#00F0FF" />
          <TelemetryValue label="Y" value={fmtPos(py)} unit={isConnected && py !== null ? 'm' : undefined} color="#00F0FF" />
          <TelemetryValue label="Z" value={fmtPos(pz)} unit={isConnected && pz !== null ? 'm' : undefined} color="#00F0FF" />
        </div>
      </div>

      {/* Attitude */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <PanelHeader title="ATTITUDE" />
        <div className="px-3 py-2">
          <TelemetryValue label="ROLL"  value={fmtAtt(roll)}  unit={isConnected && roll !== null ? '°' : undefined} />
          <TelemetryValue label="PITCH" value={fmtAtt(pitch)} unit={isConnected && pitch !== null ? '°' : undefined} />
          <TelemetryValue label="YAW"   value={fmtAtt(yaw)}   unit={isConnected && yaw !== null ? '°' : undefined} />
        </div>
      </div>

      {/* Velocity */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <PanelHeader title="VELOCITY" />
        <div className="px-3 py-2">
          <TelemetryValue label="VX" value={fmtVel(vx)} unit={isConnected && vx !== null ? 'm/s' : undefined} />
          <TelemetryValue label="VY" value={fmtVel(vy)} unit={isConnected && vy !== null ? 'm/s' : undefined} />
          <TelemetryValue label="VZ" value={fmtVel(vz)} unit={isConnected && vz !== null ? 'm/s' : undefined} />
        </div>
      </div>

      {/* Battery */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <div className="px-3 py-2">
          <BatteryBar
            percentage={isConnected ? batPct : null}
            voltage={isConnected ? batV : null}
            current={isConnected ? batA : null}
          />
        </div>
      </div>

      {/* Autonomy */}
      <div style={{ borderBottom: '1px solid #27272A' }}>
        <PanelHeader title="AUTONOMY" accent="#FFB000" />
        <div className="px-3 py-2">
          <TelemetryValue label="PLANNER" value={isConnected ? autonomy.planner : '--'} color="#A1A1AA" />
          <TelemetryValue label="LOCALIZ" value={isConnected ? autonomy.localization : '--'} color="#A1A1AA" />
          <TelemetryValue label="TARGET"  value={isConnected ? autonomy.currentTarget : '--'} color="#FFB000" />
          <TelemetryValue label="DIST"    value={isConnected ? `${autonomy.distanceToTarget.toFixed(1)} m` : '--'} />
        </div>
        <div className="px-3 pb-2">
          <p className="text-[9px] font-mono text-disabled leading-snug">
            {isConnected ? autonomy.reason : 'Awaiting real drone connection'}
          </p>
        </div>
      </div>

      {/* Wall clearance (guard feed) */}
      <WallClearancePanel clearance={clearance} minD={clearanceMin} />

      {/* Subsystem Health */}
      <div>
        <PanelHeader title="SYSTEM HEALTH" />
        <div className="px-3 py-1">
          {Object.values(health).map(sub => (
            <SystemHealthRow key={sub.name} subsystem={isConnected ? sub : { ...sub, status: 'OFFLINE' }} />
          ))}
        </div>
      </div>
    </div>
  );
}

interface HardwareTopBarProps {
  airMouseActive: boolean;
  onToggleAirMouse: () => void;
  onResetLayout?: () => void;
}

function HardwareTopBar({ airMouseActive, onToggleAirMouse, onResetLayout }: HardwareTopBarProps) {
  const navigate = useNavigate();
  const hwState = useHardwareStore(s => s.hwConnectionState);
  const isConnected = hwState === 'CONNECTED';

  const mode   = useHardwareStore(s => s.drone.mode);
  const mState = useHardwareStore(s => s.missionState);
  const timer  = useHardwareStore(s => s.missionTimer);
  const batPct = useHardwareStore(s => s.drone.battery.percentage);

  const mins = Math.floor(timer / 60).toString().padStart(2, '0');
  const secs = (timer % 60).toString().padStart(2, '0');

  // Status Badge Label and Color
  const connLabel =
    hwState === 'CONNECTED'   ? 'DRONE CONNECTED' :
    hwState === 'CONNECTING'  ? 'CONNECTING...' :
    hwState === 'DEGRADED'    ? 'LINK DEGRADED' :
    hwState === 'ERROR'       ? 'CONNECTION FAILED' :
    'DRONE DISCONNECTED';

  const connColor =
    hwState === 'CONNECTED'  ? '#00FF41' :
    hwState === 'CONNECTING' ? '#FFB000' :
    hwState === 'DEGRADED'   ? '#FF5500' :
    '#FF003C';

  const connDot =
    hwState === 'CONNECTED'  ? 'online' :
    hwState === 'CONNECTING' ? 'active' :
    hwState === 'DEGRADED'   ? 'degraded' :
    'offline';

  const setConnectModalOpen = useHardwareStore(s => s.setConnectModalOpen);
  const links = useHardwareStore(s => s.links);
  const linkColor = (st: string) =>
    st === 'CONNECTED' ? '#00FF41' : st === 'DEGRADED' ? '#FF5500' : st === 'CONNECTING' ? '#FFB000' : '#52525B';
  const linkDot = (st: string) =>
    st === 'CONNECTED' ? 'online' : st === 'DEGRADED' ? 'degraded' : st === 'CONNECTING' ? 'active' : 'offline';

  return (
    <div className="flex items-center h-10 flex-shrink-0"
      style={{ background: '#111113', borderBottom: '1px solid #27272A' }}>
      <button
        onClick={() => navigate('/')}
        className="flex items-center gap-1.5 px-3 h-full border-r text-muted hover:text-text text-[10px] font-mono tracking-wider uppercase"
        style={{ borderColor: '#27272A' }}
      >
        <ChevronLeft size={12} />BACK
      </button>

      <div className="flex items-center gap-2 px-4">
        <Radio size={12} color="#FFB000" />
        <span className="text-[11px] font-mono tracking-[0.15em] uppercase font-semibold" style={{ color: '#FFB000' }}>
          NIDAR AIR MOUSE
        </span>
        <span className="text-[9px] font-mono px-1.5 py-0.2 rounded" style={{ background: '#27272A', color: '#A1A1AA' }}>
          HARDWARE
        </span>
      </div>

      <div className="flex items-center flex-1">
        <TopBarBadge label="DRONE" value={connLabel} color={connColor} dot dotStatus={connDot} />
        <TopBarBadge label="WI-FI" value={links.ros === 'DISCONNECTED' ? 'OFF' : links.ros}
          color={linkColor(links.ros)} dot dotStatus={linkDot(links.ros)} />
        <TopBarBadge label="RADIO" value={links.radio === 'DISCONNECTED' ? 'OFF' : links.radio}
          color={linkColor(links.radio)} dot dotStatus={linkDot(links.radio)} />
        <TopBarBadge label="MODE"  value={isConnected ? mode : '--'} color={isConnected ? '#00F0FF' : '#52525B'} />
        <TopBarBadge label="MISSION" value={isConnected ? mState : '--'}
          color={!isConnected ? '#52525B' :
                 mState === 'EXPLORE' || mState === 'SURVIVOR_DETECTED' ? '#FFB000' :
                 mState === 'COMPLETE' ? '#00FF41' : mState === 'ABORT' ? '#FF003C' : '#A1A1AA'}
          dot dotStatus={!isConnected ? 'offline' : mState === 'IDLE' ? 'idle' : mState === 'ABORT' ? 'offline' : 'active'} />
        <TopBarBadge label="ELAPSED" value={isConnected ? `${mins}:${secs}` : '--:--'} color={isConnected ? '#00F0FF' : '#52525B'} />
        <TopBarBadge label="BATTERY" value={isConnected && batPct !== null ? `${batPct.toFixed(0)}%` : '--'}
          color={!isConnected || batPct === null ? '#52525B' : batPct > 50 ? '#00FF41' : batPct > 20 ? '#FF5500' : '#FF003C'} />

        <div className="flex items-center gap-1.5 px-3 py-1.5 border-l" style={{ borderColor: '#27272A' }}>
          <Activity size={9} color={isConnected ? '#FF5500' : '#52525B'} />
          <span className="text-[9px] font-mono tracking-widest uppercase" style={{ color: isConnected ? '#FF5500' : '#52525B' }}>
            GPS DENIED
          </span>
        </div>

        {/* AirMouse Master Switch in TopBar */}
        <div className="flex items-center pl-3 border-l border-zinc-800">
          <button
            onClick={onToggleAirMouse}
            className={`flex items-center gap-1.5 px-2.5 py-1 text-[9px] font-mono font-bold tracking-wider uppercase border transition-colors ${
              airMouseActive
                ? 'border-cyan-400 bg-cyan-950/40 text-cyan-300 shadow-[0_0_10px_rgba(34,211,238,0.3)]'
                : 'border-zinc-700 text-zinc-400 hover:text-zinc-200'
            }`}
          >
            <MousePointer size={10} className={airMouseActive ? 'animate-pulse' : ''} />
            AIRMOUSE: {airMouseActive ? 'ACTIVE' : 'STANDBY'}
          </button>
        </div>

        {onResetLayout && (
          <button
            onClick={onResetLayout}
            title="Reset panel sizes to defaults"
            className="flex items-center gap-1.5 px-2.5 py-1 text-[9px] font-mono tracking-wider uppercase border border-zinc-700 hover:border-zinc-500 text-zinc-400 hover:text-zinc-200 hover:bg-zinc-800/40 transition-colors ml-auto mr-2"
          >
            <RotateCcw size={10} />
            RESET LAYOUT
          </button>
        )}

        <button
          onClick={() => setConnectModalOpen(true)}
          className={`flex items-center gap-1.5 px-2.5 py-1 text-[9px] font-mono tracking-wider uppercase border border-[#FFB000]/60 text-[#FFB000] hover:bg-[#FFB000]/15 transition-colors mr-3 ${!onResetLayout ? 'ml-auto' : ''}`}
        >
          <Wifi size={10} />
          {isConnected ? 'CONNECTION SETTINGS' : 'CONNECT NEW DRONE'}
        </button>
      </div>
    </div>
  );
}

// ─── Hardware Dashboard ────────────────────────────────────────

export default function HardwareDashboard() {
  useHardwareBackend();
  const hwState     = useHardwareStore(s => s.hwConnectionState);
  const isConnectModalOpen = useHardwareStore(s => s.isConnectModalOpen);
  const setConnectModalOpen = useHardwareStore(s => s.setConnectModalOpen);

  const map         = useHardwareStore(s => s.map);
  const trajectory  = useHardwareStore(s => s.trajectory);
  const survivors   = useHardwareStore(s => s.survivors);
  const events      = useHardwareStore(s => s.events);
  const droneYaw    = useHardwareStore(s => s.drone.attitude.yaw);
  const droneX      = useHardwareStore(s => s.drone.position.x);
  const droneY      = useHardwareStore(s => s.drone.position.y);
  const arena       = useHardwareStore(s => s.arena);

  const drone       = useHardwareStore(s => s.drone);
  const clearance   = useHardwareStore(s => s.clearance);
  const airMouse    = useAirMouse(false);
  const [rightPanelTab, setRightPanelTab] = useState<'airmouse' | 'telemetry'>('telemetry');
  const [stageTab, setStageTab] = useState<'map2d' | 'view3d' | 'charts'>('map2d');

  // VS Code style resizable layout. timelineWidth is the camera's width (beside the map);
  // bottomHeight the event timeline's height. New key prefix: old saved sizes meant other panels.
  const {
    sidebarWidth,
    bottomHeight,
    timelineWidth,
    handleResizeSidebar,
    handleResizeBottom,
    handleResizeTimeline,
    handleSaveSidebar,
    handleSaveBottom,
    handleSaveTimeline,
    resetLayout,
    resetSidebar,
    resetBottom,
    resetTimeline,
  } = useResizableLayout({
    storageKeyPrefix: 'nidar_hw_a',
    defaultSidebarWidth: 340,
    minSidebarWidth: 280,
    maxSidebarWidth: 600,
    defaultBottomHeight: 170,
    minBottomHeight: 100,
    maxBottomHeight: 400,
    defaultTimelineWidth: 640,
    minTimelineWidth: 280,
    maxTimelineWidth: 1400,
  });

  const cameraStatus: CameraStatus =
    hwState === 'CONNECTED'  ? 'LIVE' :
    hwState === 'CONNECTING' ? 'CONNECTING' :
    hwState === 'ERROR'      ? 'ERROR' :
    'OFFLINE';

  return (
    <div className="flex flex-col h-screen overflow-hidden relative"
      style={{ background: '#09090B', fontFamily: 'IBM Plex Sans, sans-serif' }}>
      <HardwareTopBar
        airMouseActive={airMouse.isActive}
        onToggleAirMouse={() => (airMouse.isActive ? airMouse.stopAirMouse() : airMouse.startAirMouse())}
        onResetLayout={resetLayout}
      />

      <div className="flex flex-1 overflow-hidden select-none" style={{ minHeight: 0 }}>
        {/* LEFT: Map | Camera on top, Event Timeline below */}
        <div className="flex flex-col flex-1 overflow-hidden" style={{ minWidth: 0 }}>
          <div className="flex flex-1 overflow-hidden" style={{ minHeight: 0 }}>
            {/* Interactive Center Stage: 2D Grid Map / 3D Tactical / Live Charts */}
            <div className="flex-1 relative overflow-hidden"
              style={{ border: '1px solid #27272A', borderTop: 'none', borderLeft: 'none', minWidth: '200px' }}>
              <div className="absolute top-0 left-0 z-10 flex items-center"
                style={{ background: 'rgba(17,17,19,0.94)', borderBottom: '1px solid #27272A', borderRight: '1px solid #27272A' }}>
                {[
                  { id: 'map2d' as const,  label: '2D GRID MAP',  icon: <Layers size={10} /> },
                  { id: 'view3d' as const, label: '3D TACTICAL',  icon: <Box size={10} /> },
                  { id: 'charts' as const, label: 'LIVE CHARTS',  icon: <Activity size={10} /> },
                ].map(t => {
                  const active = stageTab === t.id;
                  return (
                    <button
                      key={t.id}
                      type="button"
                      onClick={() => setStageTab(t.id)}
                      className="flex items-center gap-1.5 px-3 py-1.5 text-[9px] font-mono tracking-[0.15em] uppercase border-r transition-colors"
                      style={{
                        borderColor: '#27272A',
                        color: active ? '#FFB000' : '#A1A1AA',
                        background: active ? 'rgba(255,176,0,0.12)' : 'transparent',
                      }}
                    >
                      {t.icon}
                      {t.label}
                    </button>
                  );
                })}
              </div>
              {stageTab === 'map2d' ? (
                <OccupancyGridMap
                  map={map}
                  droneX={droneX}
                  droneY={droneY}
                  droneYaw={droneYaw}
                  trajectory={trajectory}
                  survivors={survivors}
                  grid={arena?.grid ?? null}
                  startPoint={arena?.entry}
                  startLabel="ENTRY / EXIT"
                  emptyHint="Live 2D map appears once the drone is connected and FAST-LIO is running."
                  className="w-full h-full"
                />
              ) : stageTab === 'view3d' ? (
                <Sim3DView
                  drone={drone}
                  trajectory={trajectory}
                  arena={arena}
                  survivors={survivors}
                  className="w-full h-full"
                />
              ) : (
                <TelemetryCharts drone={drone} clearance={clearance} accent="#FFB000" />
              )}
            </div>
            {/* Draggable Vertical Divider between Map and Camera */}
            <ResizeDivider
              direction="vertical"
              onResize={handleResizeTimeline}
              onResizeEnd={handleSaveTimeline}
              onReset={resetTimeline}
              accentColor="#00F0FF"
              title="Drag horizontally to resize Map / Camera (Double-click to reset)"
            />
            {/* Live Camera, same height as the map */}
            <div className="flex flex-col overflow-hidden flex-shrink-0" style={{ width: `${timelineWidth}px` }}>
              <PanelHeader title="LIVE CAMERA — REAL STREAM" accent="#00F0FF" />
              <div className="flex-1 overflow-hidden">
                <CameraView mode="hardware" status={cameraStatus} className="w-full h-full" />
              </div>
            </div>
          </div>
          {/* Draggable Horizontal Divider between Map/Camera and the Event Timeline */}
          <ResizeDivider
            direction="horizontal"
            onResize={handleResizeBottom}
            onResizeEnd={handleSaveBottom}
            onReset={resetBottom}
            accentColor="#FFB000"
            title="Drag vertically to resize Map+Camera / Timeline (Double-click to reset)"
          />
          <div className="flex flex-col flex-shrink-0 overflow-hidden" style={{ height: `${bottomHeight}px` }}>
            <PanelHeader title="EVENT TIMELINE" />
            <div className="flex-1 overflow-hidden px-1 py-1">
              <EventTimeline events={events} maxHeight="100%" />
            </div>
          </div>
        </div>
        {/* Draggable Vertical Divider between Main Content and Right Sidebar */}
        <ResizeDivider
          direction="vertical"
          onResize={handleResizeSidebar}
          onResizeEnd={handleSaveSidebar}
          onReset={resetSidebar}
          accentColor="#FFB000"
          title="Drag horizontally to resize Right Sidebar (Double-click to reset)"
        />
        {/* RIGHT SIDEBAR: controls always on top, then survivors, then telemetry / AirMouse tabs */}
        <div
          className="flex-shrink-0 flex flex-col overflow-hidden"
          style={{ width: `${sidebarWidth}px`, background: '#111113' }}
        >
          <div className="flex-shrink-0 p-3" style={{ borderBottom: '1px solid #27272A' }}>
            <HardwareControls />
          </div>
          <div className="overflow-hidden" style={{ flex: '1 1 0', minHeight: '120px' }}>
            <SurvivorPanel />
          </div>
          <div className="overflow-hidden flex flex-col" style={{ flex: '1.4 1 0', minHeight: 0, borderTop: '1px solid #27272A' }}>
            {/* Tab Switcher */}
            <div className="flex border-b border-zinc-800 bg-[#141518] text-[10px] font-mono font-bold tracking-wider uppercase flex-shrink-0">
              <button
                onClick={() => setRightPanelTab('telemetry')}
                className={`flex-1 py-2 flex items-center justify-center gap-1.5 border-b-2 transition-colors ${
                  rightPanelTab === 'telemetry'
                    ? 'border-[#FFB000] text-[#FFB000] bg-[#FFB000]/10'
                    : 'border-transparent text-zinc-400 hover:text-zinc-200'
                }`}
              >
                <Activity size={11} />
                CHECKS + TELEMETRY
              </button>
              <button
                onClick={() => setRightPanelTab('airmouse')}
                className={`flex-1 py-2 flex items-center justify-center gap-1.5 border-b-2 transition-colors ${
                  rightPanelTab === 'airmouse'
                    ? 'border-[#FFB000] text-[#FFB000] bg-[#FFB000]/10'
                    : 'border-transparent text-zinc-400 hover:text-zinc-200'
                }`}
              >
                <MousePointer size={11} />
                AIRMOUSE
              </button>
            </div>
            <div className="flex-1 overflow-hidden">
              {rightPanelTab === 'airmouse' ? (
                <AirMouseDashboard
                  isActive={airMouse.isActive}
                  onToggleActive={() => (airMouse.isActive ? airMouse.stopAirMouse() : airMouse.startAirMouse())}
                  connectionState={airMouse.connectionState}
                  connectionError={airMouse.connectionError}
                  settings={airMouse.settings}
                  onUpdateSettings={airMouse.updateSettings}
                  onCenterCursor={airMouse.centerCursor}
                  diagnostics={airMouse.diagnostics}
                  rawSensor={airMouse.rawSensor}
                />
              ) : (
                <HardwareTelemetryPanel />
              )}
            </div>
          </div>
        </div>
      </div>
      {/* Zero-lag Visual Virtual Cursor Overlay */}
      <AirMouseOverlay
        isActive={airMouse.isActive}
        subscribeCursor={airMouse.subscribeCursor}
      />

      <ConnectDroneModal
        isOpen={isConnectModalOpen}
        onClose={() => setConnectModalOpen(false)}
      />
    </div>
  );
}

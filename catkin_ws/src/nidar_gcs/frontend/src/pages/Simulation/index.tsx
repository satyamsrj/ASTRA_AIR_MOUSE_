import { memo, useEffect, useState, useRef } from 'react';
import { useNavigate } from 'react-router-dom';
import {
  ChevronLeft, Play, Pause, RotateCcw, FastForward, Layers, Monitor, ShieldAlert,
  Box, Activity, Info,
} from 'lucide-react';
import { useSimulationStore } from '@/store';
import { useSimulationBackend, SIM_API_BASE } from '@/hooks/useSimulationBackend';
import { SimulationProvider } from '@/providers/SimulationProvider';
import { OccupancyGridMap } from '@/components/map/OccupancyGridMap';
import { Sim3DView } from '@/components/simulation/Sim3DView';
import { CameraView } from '@/components/camera/CameraView';
import {
  SystemHealthRow, TelemetryValue, PanelHeader,
  MissionStateTracker, EventTimeline, BatteryBar, TopBarBadge,
  AttitudeHUD, TelemetryCharts,
} from '@/components/shared';
import { ResizeDivider } from '@/components/shared/ResizeDivider';
import { WallClearancePanel } from '@/components/shared/WallClearancePanel';
import { useResizableLayout } from '@/hooks/useResizableLayout';

// ─── Simulation Controls ──────────────────────────────────────

// START / PAUSE / RESET go to the GCS backend, which runs the real simulation
// (scripts/test_takeoff.sh), pauses Gazebo physics, or stops every simulation process.
const simProvider = new SimulationProvider(SIM_API_BASE);

const SimControls = memo(function SimControls({ simAvailable }: { simAvailable: boolean }) {
  const scenario    = useSimulationStore(s => s.simConfig.scenario);
  const simState    = useSimulationStore(s => s.simConfig.state);
  const arenaName   = useSimulationStore(s => s.arena?.name);
  const setSimConfig = useSimulationStore(s => s.setSimConfig);

  const [speed, setSpeed] = useState(1);
  const [showSimHelp, setShowSimHelp] = useState(false);

  const handleStart = () => {
    if (!simAvailable) {
      setShowSimHelp(true);
    }
    void simProvider.sendSimControl('start', { scenario });
  };
  const handlePause = () => { void simProvider.sendSimControl('pause'); };
  const handleStop = () => { void simProvider.sendSimControl('reset'); };

  // Emergency abort (brief §4, §10): same two-press confirm as the Hardware page's button.
  // Confirmed abort commands PX4 AUTO.LAND through the backend.
  const missionState = useSimulationStore(s => s.missionState);
  const [abortArmed, setAbortArmed] = useState(false);
  const [abortCountdown, setAbortCountdown] = useState(0);
  const abortTimerRef = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  const aborted = missionState === 'ABORT';
  const handleAbortPress = () => {
    if (aborted) return;
    if (!abortArmed) {
      setAbortArmed(true);
      setAbortCountdown(3);
      const interval = setInterval(() => {
        setAbortCountdown(c => {
          if (c <= 1) { clearInterval(interval); setAbortArmed(false); return 0; }
          return c - 1;
        });
      }, 1000);
      abortTimerRef.current = setTimeout(() => setAbortArmed(false), 3500);
      return;
    }
    clearTimeout(abortTimerRef.current);
    setAbortArmed(false);
    void simProvider.triggerAbort();
  };
  // RESET stops every simulation process. While a mission is running it needs a second press
  // within 4 s (same pattern as the abort); with nothing running it resets at once.
  const [resetArmed, setResetArmed] = useState(false);
  const resetTimerRef = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  useEffect(() => () => clearTimeout(resetTimerRef.current), []);
  const missionRunning = (simState === 'RUNNING' || simState === 'PAUSED' || simState === 'STARTING')
    && missionState !== 'IDLE' && missionState !== 'COMPLETE';
  const handleReset = () => {
    if (!missionRunning) { handleStop(); return; }
    if (!resetArmed) {
      setResetArmed(true);
      resetTimerRef.current = setTimeout(() => setResetArmed(false), 4000);
      return;
    }
    clearTimeout(resetTimerRef.current);
    setResetArmed(false);
    handleStop();
  };
  const cycleSpeed = () => {
    const speeds = [0.5, 1, 2, 4];
    const idx = speeds.indexOf(speed);
    const next = speeds[(idx + 1) % speeds.length];
    setSpeed(next);
  };

  const btnBase = 'flex items-center gap-1.5 px-3 py-1.5 text-[10px] font-mono tracking-wider uppercase border transition-all duration-150';
  const scenarioLabel = arenaName ? `SCENARIO_01 (${arenaName.toUpperCase()})` : 'SCENARIO_01';

  return (
    <div className="relative flex items-center" style={{ borderTop: '1px solid #27272A', background: '#111113' }}>
      {showSimHelp && (
        <div
          className="absolute bottom-11 left-3 z-30 max-w-lg p-3 border text-[10px] font-mono shadow-xl"
          style={{ background: '#111113', borderColor: '#FFB000', color: '#E4E4E7' }}
        >
          <div className="flex items-center justify-between mb-1.5">
            <span className="font-bold uppercase tracking-wider" style={{ color: '#FFB000' }}>
              SIMULATION RUNTIME NOT AVAILABLE ON THIS HOST
            </span>
            <button type="button" onClick={() => setShowSimHelp(false)} className="text-muted hover:text-text px-1">✕</button>
          </div>
          <p className="text-muted leading-relaxed">
            Gazebo Classic, PX4 SITL, FAST-LIO2, and FUEL require Linux + ROS Noetic.
            Launch via Docker (<span className="text-cyan">python run.py gcs</span>) or on Ubuntu (<span className="text-cyan">./application/launch_gcs.sh</span>).
            Meanwhile, you can explore the interactive 2D Grid, 3D Tactical View, Live Charts, or switch to <span className="text-amber">REAL HARDWARE</span> for Radio/RTSP links.
          </p>
        </div>
      )}

      <div className="flex items-center border-r" style={{ borderColor: '#27272A' }}>
        <div className="flex items-center gap-2 px-3 py-1.5 border-r" style={{ borderColor: '#27272A' }}>
          <Layers size={10} color="#A1A1AA" />
          <span className="text-[9px] font-mono text-disabled uppercase tracking-wider">SCENARIO</span>
          <select
            value={scenario}
            onChange={e => setSimConfig({ scenario: e.target.value })}
            className="text-[10px] font-mono border px-2 py-0.5 outline-none"
            style={{ background: '#18181B', color: '#00F0FF', borderColor: '#27272A', minWidth: 130 }}
          >
            <option value="scenario_01">{scenarioLabel}</option>
          </select>
        </div>
        <button
          onClick={cycleSpeed}
          title="UI display speed multiplier"
          className={`${btnBase} text-muted hover:text-text`}
          style={{ borderColor: 'transparent', background: 'transparent' }}
        >
          <FastForward size={10} />
          SPEED {speed}x
        </button>
        {!simAvailable && (
          <button
            type="button"
            onClick={() => setShowSimHelp(v => !v)}
            className="flex items-center gap-1 px-2.5 py-1.5 text-[9px] font-mono uppercase tracking-wider border-l hover:opacity-90"
            style={{ borderColor: '#27272A', color: '#FFB000', background: 'rgba(255,176,0,0.08)' }}
          >
            <Info size={10} />
            ROS/DOCKER INFO
          </button>
        )}
      </div>

      <div className="flex items-center flex-1 justify-center">
        <button
          onClick={handleStart}
          disabled={simState === 'RUNNING'}
          className={`${btnBase} ${simState === 'RUNNING' ? 'opacity-30 cursor-not-allowed' : 'hover:text-green'}`}
          style={{ color: '#00FF41', borderColor: '#27272A', background: 'transparent' }}
        >
          <Play size={10} />START
        </button>
        <button
          onClick={handlePause}
          disabled={simState !== 'RUNNING'}
          className={`${btnBase} ${simState !== 'RUNNING' ? 'opacity-30 cursor-not-allowed' : 'hover:text-amber'}`}
          style={{ color: '#FFB000', borderColor: '#27272A', background: 'transparent', borderLeft: 'none' }}
        >
          <Pause size={10} />PAUSE
        </button>
        <button
          onClick={handleReset}
          className={`${btnBase} hover:text-red`}
          title={missionRunning ? 'A mission is running: press twice to stop and reset' : 'Stop every simulation process'}
          style={resetArmed
            ? { color: '#09090B', borderColor: '#FF003C', background: '#FF003C', borderLeft: 'none' }
            : { color: '#FF003C', borderColor: '#27272A', background: 'transparent', borderLeft: 'none' }}
        >
          <RotateCcw size={9} />{resetArmed ? 'CONFIRM RESET — MISSION RUNNING' : 'RESET'}
        </button>
        <button
          onClick={handleAbortPress}
          disabled={aborted || simState === 'STOPPED'}
          className={`${btnBase} font-bold ${aborted || simState === 'STOPPED' ? 'opacity-30 cursor-not-allowed' : ''}`}
          style={abortArmed ? {
            background: '#FF003C', borderColor: '#FF003C', color: '#09090B', marginLeft: 12,
            boxShadow: '0 0 20px rgba(255,0,60,0.6)',
          } : {
            background: '#110007', borderColor: '#FF003C', color: '#FF003C', marginLeft: 12,
          }}
        >
          <ShieldAlert size={10} />
          {aborted ? 'ABORT ACTIVE' : abortArmed ? `CONFIRM ABORT (${abortCountdown})` : 'EMERGENCY ABORT'}
        </button>
      </div>

      <div className="flex items-center gap-2 px-3 py-1.5 border-l text-[9px] font-mono" style={{ borderColor: '#27272A' }}>
        <span className={`status-dot ${simState === 'RUNNING' ? 'active' : simState === 'PAUSED' ? 'degraded' : 'idle'}`} />
        <span className="tracking-wider text-muted uppercase">{simState}</span>
      </div>
    </div>
  );
});

// ─── Telemetry panel ──────────────────────────────────────────
// Every block subscribes to its own few fields and is memoised, so a 10 Hz position update
// re-renders the POSITION rows only, not the whole sidebar (health list, survivors, tracker).

const BORDER = { borderBottom: '1px solid #27272A' } as const;
const fmt = (v: number | null, d: number) => (v !== null ? v.toFixed(d) : '--');
const deg = (v: number | null) => (v !== null ? (v * 180 / Math.PI).toFixed(1) : '--');

const MissionPanel = memo(function MissionPanel() {
  const missionState  = useSimulationStore(s => s.missionState);
  const missionPhases = useSimulationStore(s => s.missionPhases);
  const missionTimer  = useSimulationStore(s => s.missionTimer);
  const mins = Math.floor(missionTimer / 60).toString().padStart(2, '0');
  const secs = (missionTimer % 60).toString().padStart(2, '0');
  return (
    <div style={BORDER}>
      <PanelHeader title="MISSION" accent="#FFB000" />
      <div className="px-3 py-2">
        <TelemetryValue label="STATE"   value={missionState} color="#FFB000" />
        <TelemetryValue label="ELAPSED" value={`${mins}:${secs}`} color="#00F0FF" />
      </div>
      <div className="px-3 pb-3">
        <MissionStateTracker phases={missionPhases} current={missionState} />
      </div>
    </div>
  );
});

/** Survivors: grid box and position of every tagged survivor (brief §1, §6). Entry styling is
 *  the Hardware page's SurvivorPanel. */
const SurvivorsPanel = memo(function SurvivorsPanel() {
  const survivors = useSimulationStore(s => s.survivors);
  return (
    <div style={BORDER}>
      <PanelHeader
        title="SURVIVORS"
        accent="#00FF41"
        right={
          <div className="flex items-center gap-1 text-[11px] font-mono tabular-nums" style={{ color: '#00FF41' }}>
            <span className="font-bold">{String(survivors.length).padStart(2, '0')}</span>
            <span className="text-muted"> / 06</span>
          </div>
        }
      />
      {survivors.length === 0 ? (
        <div className="flex items-center justify-center h-12 text-[10px] font-mono text-disabled uppercase tracking-wider">
          NO SURVIVORS DETECTED
        </div>
      ) : (
        survivors.map(s => {
          const confColor = s.confidence >= 90 ? '#00FF41' : s.confidence >= 70 ? '#FFB000' : '#FF5500';
          return (
            <div key={s.id} className="px-3 py-2 border-b" style={{ borderColor: '#1c1c1f' }}>
              <div className="flex items-center justify-between mb-1">
                <span className="text-[11px] font-mono font-bold tracking-wider" style={{ color: '#00FF41' }}>
                  SURVIVOR #{String(s.id).padStart(2, '0')}
                </span>
                <span className="text-[9px] font-mono px-1.5 py-0.5 rounded-sm"
                  style={{ background: 'rgba(0,255,65,0.1)', color: '#00FF41', border: '1px solid rgba(0,255,65,0.3)' }}>
                  {s.status}
                </span>
              </div>
              <div className="flex gap-4">
                <div>
                  <div className="text-[9px] font-mono text-disabled uppercase tracking-wider">GRID</div>
                  <div className="text-[12px] font-mono font-bold" style={{ color: '#00F0FF' }}>{s.gridLabel}</div>
                </div>
                <div>
                  <div className="text-[9px] font-mono text-disabled uppercase tracking-wider">CONF</div>
                  <div className="text-[12px] font-mono font-bold tabular-nums" style={{ color: confColor }}>
                    {s.confidence.toFixed(1)}%
                  </div>
                </div>
              </div>
              <div className="mt-1 text-[9px] font-mono text-muted tabular-nums">
                X:{fmt(s.position.x, 2)} Y:{fmt(s.position.y, 2)} Z:{fmt(s.position.z, 2)}
              </div>
              <div className="mt-1.5 h-1 w-full rounded-sm overflow-hidden" style={{ background: '#27272A' }}>
                <div className="h-full" style={{ width: `${s.confidence}%`, background: confColor }} />
              </div>
            </div>
          );
        })
      )}
    </div>
  );
});

const PositionPanel = memo(function PositionPanel() {
  const px = useSimulationStore(s => s.drone.position.x);
  const py = useSimulationStore(s => s.drone.position.y);
  const pz = useSimulationStore(s => s.drone.position.z);
  const u = (v: number | null) => (v !== null ? 'm' : undefined);
  return (
    <div style={BORDER}>
      <PanelHeader title="POSITION  (LOCAL XYZ)" accent="#00F0FF" />
      <div className="px-3 py-2">
        <TelemetryValue label="X" value={fmt(px, 3)} unit={u(px)} color="#00F0FF" />
        <TelemetryValue label="Y" value={fmt(py, 3)} unit={u(py)} color="#00F0FF" />
        <TelemetryValue label="Z" value={fmt(pz, 3)} unit={u(pz)} color="#00F0FF" />
      </div>
    </div>
  );
});

const AttitudePanel = memo(function AttitudePanel() {
  const roll  = useSimulationStore(s => s.drone.attitude.roll);
  const pitch = useSimulationStore(s => s.drone.attitude.pitch);
  const yaw   = useSimulationStore(s => s.drone.attitude.yaw);
  const u = (v: number | null) => (v !== null ? '°' : undefined);
  return (
    <div style={BORDER}>
      <PanelHeader title="ATTITUDE" />
      <div className="px-3 py-2">
        <TelemetryValue label="ROLL"  value={deg(roll)}  unit={u(roll)} />
        <TelemetryValue label="PITCH" value={deg(pitch)} unit={u(pitch)} />
        <TelemetryValue label="YAW"   value={deg(yaw)}   unit={u(yaw)} />
      </div>
    </div>
  );
});

const VelocityPanel = memo(function VelocityPanel() {
  const vx = useSimulationStore(s => s.drone.velocity.x);
  const vy = useSimulationStore(s => s.drone.velocity.y);
  const vz = useSimulationStore(s => s.drone.velocity.z);
  const u = (v: number | null) => (v !== null ? 'm/s' : undefined);
  return (
    <div style={BORDER}>
      <PanelHeader title="VELOCITY" />
      <div className="px-3 py-2">
        <TelemetryValue label="VX" value={fmt(vx, 2)} unit={u(vx)} />
        <TelemetryValue label="VY" value={fmt(vy, 2)} unit={u(vy)} />
        <TelemetryValue label="VZ" value={fmt(vz, 2)} unit={u(vz)} />
      </div>
    </div>
  );
});

const BatteryPanel = memo(function BatteryPanel() {
  const batPct = useSimulationStore(s => s.drone.battery.percentage);
  const batV   = useSimulationStore(s => s.drone.battery.voltage);
  const batA   = useSimulationStore(s => s.drone.battery.current);
  return (
    <div style={BORDER}>
      <div className="px-3 py-2">
        <BatteryBar percentage={batPct} voltage={batV} current={batA} />
      </div>
    </div>
  );
});

const Px4Panel = memo(function Px4Panel() {
  const mode     = useSimulationStore(s => s.drone.mode);
  const scenario = useSimulationStore(s => s.simConfig.scenario);
  return (
    <div style={BORDER}>
      <PanelHeader title="PX4 SITL" />
      <div className="px-3 py-2">
        <TelemetryValue label="MODE"     value={mode} color="#00F0FF" />
        <TelemetryValue label="SCENARIO" value={scenario.toUpperCase()} />
      </div>
    </div>
  );
});

const AutonomyPanel = memo(function AutonomyPanel() {
  const autonomy = useSimulationStore(s => s.autonomy);
  const wp       = useSimulationStore(s => s.nextWaypoint);
  return (
    <div style={BORDER}>
      <PanelHeader title="AUTONOMY" accent="#FFB000" />
      <div className="px-3 py-2">
        <TelemetryValue label="PLANNER" value={autonomy.planner}      color="#A1A1AA" />
        <TelemetryValue label="LOCALIZ" value={autonomy.localization} color="#A1A1AA" />
        <TelemetryValue label="TARGET"  value={autonomy.currentTarget} color="#FFB000" />
        <TelemetryValue label="DIST"    value={`${autonomy.distanceToTarget.toFixed(1)} m`} />
        {/* Next waypoint: magenta, the same colour as its marker on the 2D map */}
        <div className="flex items-center justify-between py-1" title={wp ? `source: ${wp.source}` : 'no waypoint published'}>
          <span className="text-[10px] font-mono tracking-widest uppercase" style={{ color: '#E040FB' }}>NEXT WP</span>
          <span className="text-[12px] font-mono font-medium tabular-nums" style={{ color: wp ? '#E040FB' : '#71717A' }}>
            {wp
              ? <>({wp.x.toFixed(1)}, {wp.y.toFixed(1)}){wp.distance !== null && <span className="ml-1.5">{wp.distance.toFixed(1)}<span className="text-muted ml-0.5 text-[10px] font-normal">m</span></span>}</>
              : '--'}
          </span>
        </div>
        {wp && <div className="text-right text-[9px] font-mono text-disabled tracking-wider uppercase -mt-0.5">{wp.source}</div>}
      </div>
      <div className="px-3 pb-2">
        <p className="text-[10px] font-mono text-muted leading-snug">{autonomy.reason}</p>
      </div>
    </div>
  );
});

const ClearanceBlock = memo(function ClearanceBlock() {
  const clearance    = useSimulationStore(s => s.clearance);
  const clearanceMin = useSimulationStore(s => s.clearanceMin);
  return <WallClearancePanel clearance={clearance} minD={clearanceMin} />;
});

const HealthPanel = memo(function HealthPanel() {
  const health = useSimulationStore(s => s.health);
  return (
    <div>
      <PanelHeader title="SYSTEM HEALTH" />
      <div className="px-3 py-1">
        {Object.values(health).map(sub => (
          <SystemHealthRow key={sub.name} subsystem={sub} />
        ))}
      </div>
    </div>
  );
});

const SimHudPanel = memo(function SimHudPanel() {
  const attitude = useSimulationStore(s => s.drone.attitude);
  const position = useSimulationStore(s => s.drone.position);
  const velocity = useSimulationStore(s => s.drone.velocity);
  return <AttitudeHUD attitude={attitude} position={position} velocity={velocity} accent="#00F0FF" />;
});

const SimTelemetry = memo(function SimTelemetry() {
  return (
    <div className="flex flex-col h-full overflow-y-auto" style={{ scrollbarWidth: 'thin' }}>
      <SimHudPanel />
      <MissionPanel />
      <SurvivorsPanel />
      <PositionPanel />
      <AttitudePanel />
      <VelocityPanel />
      <BatteryPanel />
      <Px4Panel />
      <AutonomyPanel />
      <ClearanceBlock />
      <HealthPanel />
    </div>
  );
});

// ─── Top Bar ──────────────────────────────────────────────────

interface SimTopBarProps {
  onResetLayout?: () => void;
}

const SimTopBar = memo(function SimTopBar({ onResetLayout }: SimTopBarProps) {
  const navigate = useNavigate();
  const gazebo    = useSimulationStore(s => s.simConfig.gazeboConnected);
  const px4Sitl   = useSimulationStore(s => s.simConfig.px4SitlConnected);
  const ros2      = useSimulationStore(s => s.simConfig.ros2Connected);
  const simState  = useSimulationStore(s => s.simConfig.state);
  const mState    = useSimulationStore(s => s.missionState);
  const timer     = useSimulationStore(s => s.missionTimer);
  const batPct    = useSimulationStore(s => s.drone.battery.percentage);

  const mins = Math.floor(timer / 60).toString().padStart(2, '0');
  const secs = (timer % 60).toString().padStart(2, '0');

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
        <Monitor size={12} color="#00F0FF" />
        <span className="text-[11px] font-mono tracking-[0.15em] uppercase" style={{ color: '#00F0FF' }}>
          NIDAR SIMULATION
        </span>
      </div>
      <div className="flex items-center flex-1">
        <TopBarBadge label="GAZEBO"   value={gazebo  ? 'CONNECTED' : 'OFFLINE'} color={gazebo  ? '#00FF41' : '#FF003C'} dot dotStatus={gazebo  ? 'online' : 'offline'} />
        <TopBarBadge label="PX4 SITL" value={px4Sitl ? 'CONNECTED' : 'OFFLINE'} color={px4Sitl ? '#00FF41' : '#FF003C'} dot dotStatus={px4Sitl ? 'online' : 'offline'} />
        <TopBarBadge label="ROS 2"    value={ros2    ? 'CONNECTED' : 'OFFLINE'} color={ros2    ? '#00FF41' : '#FF003C'} dot dotStatus={ros2    ? 'online' : 'offline'} />
        <TopBarBadge label="MISSION"  value={mState}
          color={mState === 'EXPLORE' || mState === 'SURVIVOR_DETECTED' ? '#FFB000' : mState === 'COMPLETE' ? '#00FF41' : mState === 'ABORT' ? '#FF003C' : '#A1A1AA'}
          dot dotStatus={mState === 'IDLE' ? 'idle' : 'active'} />
        <TopBarBadge label="ELAPSED"  value={`${mins}:${secs}`} color="#00F0FF" />
        <TopBarBadge label="BATTERY"  value={batPct !== null ? `${batPct.toFixed(0)}%` : '--'}
          color={batPct === null ? '#A1A1AA' : batPct > 50 ? '#00FF41' : batPct > 20 ? '#FFB000' : '#FF003C'} />

        {onResetLayout && (
          <button
            onClick={onResetLayout}
            title="Reset panel sizes to defaults"
            className="flex items-center gap-1.5 px-2.5 py-1 text-[9px] font-mono tracking-wider uppercase border border-zinc-700 hover:border-zinc-500 text-zinc-400 hover:text-zinc-200 hover:bg-zinc-800/40 transition-colors ml-auto mr-3"
          >
            <RotateCcw size={10} />
            RESET LAYOUT
          </button>
        )}
      </div>
      <div className={`flex items-center gap-2 px-4 h-full border-l ${!onResetLayout ? 'ml-auto' : ''}`} style={{ borderColor: '#27272A' }}>
        <span className={`status-dot ${simState === 'RUNNING' ? 'active' : 'idle'}`} />
        <span className="text-[9px] font-mono tracking-widest text-muted uppercase">SIM {simState}</span>
      </div>
    </div>
  );
});

// ─── Simulation Dashboard ─────────────────────────────────────

// The map and the timeline subscribe to the fast-changing store fields themselves, so the page
// (layout, dividers, camera, sidebar) does not re-render on every 10 Hz telemetry tick.

const SimMap = memo(function SimMap() {
  const map        = useSimulationStore(s => s.map);
  const trajectory = useSimulationStore(s => s.trajectory);
  const survivors  = useSimulationStore(s => s.survivors);
  const arena      = useSimulationStore(s => s.arena);
  const droneX     = useSimulationStore(s => s.drone.position.x);
  const droneY     = useSimulationStore(s => s.drone.position.y);
  const droneYaw   = useSimulationStore(s => s.drone.attitude.yaw);
  const nextWp     = useSimulationStore(s => s.nextWaypoint);
  return (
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
      nextWaypoint={nextWp}
      emptyHint="Live 2D map appears once the simulation is running. Press START."
      className="w-full h-full"
    />
  );
});

const Sim3DStage = memo(function Sim3DStage() {
  const drone = useSimulationStore(s => s.drone);
  const trajectory = useSimulationStore(s => s.trajectory);
  const arena = useSimulationStore(s => s.arena);
  const survivors = useSimulationStore(s => s.survivors);
  const nextWaypoint = useSimulationStore(s => s.nextWaypoint);
  return (
    <Sim3DView
      drone={drone}
      trajectory={trajectory}
      arena={arena}
      survivors={survivors}
      nextWaypoint={nextWaypoint}
      className="w-full h-full"
    />
  );
});

const SimChartsStage = memo(function SimChartsStage() {
  const drone = useSimulationStore(s => s.drone);
  const clearance = useSimulationStore(s => s.clearance);
  return <TelemetryCharts drone={drone} clearance={clearance} accent="#00F0FF" />;
});

const SimTimeline = memo(function SimTimeline() {
  const events = useSimulationStore(s => s.events);
  return <EventTimeline events={events} maxHeight="100%" />;
});

export default function SimulationDashboard() {
  useSimulationBackend();
  const [stageTab, setStageTab] = useState<'map2d' | 'view3d' | 'charts'>('map2d');
  const [simAvailable, setSimAvailable] = useState(true);

  useEffect(() => {
    fetch(`${SIM_API_BASE}/api/system/status`)
      .then(r => (r.ok ? r.json() : null))
      .then(d => { if (d && typeof d.sim_available === 'boolean') setSimAvailable(d.sim_available); })
      .catch(() => {});
  }, []);

  // VS Code style resizable layout for Simulation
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
    // timelineWidth is the camera's width (beside the map); bottomHeight the event timeline's
    // height. New key prefix: old saved sizes meant other panels.
    storageKeyPrefix: 'nidar_sim_a',
    defaultSidebarWidth: 260,
    minSidebarWidth: 180,
    maxSidebarWidth: 600,
    defaultBottomHeight: 170,
    minBottomHeight: 100,
    maxBottomHeight: 400,
    defaultTimelineWidth: 640,
    minTimelineWidth: 280,
    maxTimelineWidth: 1400,
  });

  return (
    <div className="flex flex-col h-screen overflow-hidden"
      style={{ background: '#09090B', fontFamily: 'IBM Plex Sans, sans-serif' }}>
      <SimTopBar onResetLayout={resetLayout} />
      <div className="flex flex-1 overflow-hidden select-none" style={{ minHeight: 0 }}>
        {/* LEFT: map | camera on top (layout A, as the Hardware page), event timeline below */}
        <div className="flex flex-col flex-1 overflow-hidden" style={{ minWidth: 0 }}>
          <div className="flex flex-1 overflow-hidden" style={{ minHeight: 0 }}>
            {/* Interactive Center Stage: 2D Grid Map / 3D Tactical / Live Charts */}
            <div className="flex-1 relative overflow-hidden"
              style={{ border: '1px solid #27272A', borderTop: 'none', borderLeft: 'none', minWidth: '200px' }}>
              <div
                className="absolute top-0 left-0 z-10 flex items-center"
                style={{ background: 'rgba(17,17,19,0.94)', borderBottom: '1px solid #27272A', borderRight: '1px solid #27272A' }}
              >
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
                        color: active ? '#00F0FF' : '#A1A1AA',
                        background: active ? 'rgba(0,240,255,0.12)' : 'transparent',
                      }}
                    >
                      {t.icon}
                      {t.label}
                    </button>
                  );
                })}
              </div>
              {stageTab === 'map2d' ? <SimMap /> : stageTab === 'view3d' ? <Sim3DStage /> : <SimChartsStage />}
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

            {/* Simulated camera, same height as the map */}
            <div className="flex flex-col overflow-hidden flex-shrink-0" style={{ width: `${timelineWidth}px` }}>
              <PanelHeader title="SIMULATED CAMERA — YOLO OVERLAY" accent="#00F0FF" />
              <div className="flex-1 overflow-hidden">
                <CameraView mode="simulation" className="w-full h-full" />
              </div>
            </div>
          </div>

          {/* Draggable Horizontal Divider between Map/Camera and the Event Timeline */}
          <ResizeDivider
            direction="horizontal"
            onResize={handleResizeBottom}
            onResizeEnd={handleSaveBottom}
            onReset={resetBottom}
            accentColor="#00F0FF"
            title="Drag vertically to resize Map+Camera / Timeline (Double-click to reset)"
          />

          <div className="flex flex-col flex-shrink-0 overflow-hidden" style={{ height: `${bottomHeight}px` }}>
            <PanelHeader title="EVENT TIMELINE" />
            <div className="flex-1 overflow-hidden px-1 py-1">
              <SimTimeline />
            </div>
          </div>
        </div>

        {/* Draggable Vertical Divider */}
        <ResizeDivider
          direction="vertical"
          onResize={handleResizeSidebar}
          onResizeEnd={handleSaveSidebar}
          onReset={resetSidebar}
          accentColor="#00F0FF"
          title="Drag horizontally to resize Right Telemetry (Double-click to reset)"
        />

        {/* RIGHT: Telemetry */}
        <div className="flex-shrink-0 overflow-hidden flex flex-col"
          style={{ width: `${sidebarWidth}px`, background: '#111113' }}>
          <SimTelemetry />
        </div>
      </div>

      <SimControls simAvailable={simAvailable} />
    </div>
  );
}

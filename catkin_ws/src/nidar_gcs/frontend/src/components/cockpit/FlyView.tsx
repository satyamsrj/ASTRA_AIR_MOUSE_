import { memo, useState } from 'react';
import { motion, AnimatePresence } from 'motion/react';
import { ChevronUp, ChevronDown, Crosshair, MapPin, Navigation, Terminal, X } from 'lucide-react';
import { OccupancyGridMap, type MapCoordEvent } from '@/components/map/OccupancyGridMap';
import { CameraView } from '@/components/camera/CameraView';
import { Sim3DView } from '@/components/simulation/Sim3DView';
import { EventTimeline, SlideToConfirm, type PendingConfirmation } from '@/components/shared';
import { LeftRail } from './LeftRail';
import { CameraPipCard } from './CameraPipCard';
import { RightHudPanel } from './RightHudPanel';
import type { DataSource, LocalMissionPlan } from './cockpitTypes';
import type {
  AutonomyInfo, DroneState, MissionEvent, MissionPhase, MissionState,
  NextWaypoint, OccupancyGrid, Survivor, SystemHealth, TrajectoryPoint, WallClearance,
} from '@/types';
import type { ArenaInfo, OnboardStatus } from '@/store';
import type { useAirMouse } from '@/hooks/useAirMouse';

interface FlyViewProps {
  source: DataSource;
  canSwitchSource: boolean;
  onToggleSource: () => void;
  drone: DroneState;
  map: OccupancyGrid | null;
  trajectory: TrajectoryPoint[];
  survivors: Survivor[];
  arena: ArenaInfo | null;
  nextWaypoint: NextWaypoint | null;
  missionState: MissionState;
  missionPhases: MissionPhase[];
  missionTimer: number;
  autonomy: AutonomyInfo;
  health: SystemHealth;
  clearance: WallClearance | null;
  clearanceMin: number | null;
  events: MissionEvent[];
  simState: string;
  simAvailable: boolean;
  hwConnected: boolean;
  armed: boolean;
  onboard: OnboardStatus | null;
  plan: LocalMissionPlan;
  onAddWaypoint: (x: number, y: number, z?: number, note?: string) => void;
  onSetCustomOrigin: (origin: { x: number; y: number } | null) => void;
  onClearTrail: () => void;
  onOpenConnect: () => void;
  pendingConfirm: PendingConfirmation | null;
  onRequestConfirm: (c: PendingConfirmation) => void;
  onCancelConfirm: () => void;
  onSimControl: (action: 'start' | 'pause' | 'reset') => void;
  onHwCommand: (action: 'takeoff' | 'land' | 'abort') => void;
  logsOpen: boolean;
  onToggleLogs: () => void;
  notice: string | null;
  onNotice: (msg: string) => void;
  airMouse: ReturnType<typeof useAirMouse>;
}

export const FlyView = memo(function FlyView({
  source,
  canSwitchSource,
  onToggleSource,
  drone,
  map,
  trajectory,
  survivors,
  arena,
  nextWaypoint,
  missionState,
  missionPhases,
  missionTimer,
  autonomy,
  health,
  clearance,
  clearanceMin,
  events,
  simState,
  simAvailable,
  hwConnected,
  armed,
  onboard,
  plan,
  onAddWaypoint,
  onSetCustomOrigin,
  onClearTrail,
  onOpenConnect,
  pendingConfirm,
  onRequestConfirm,
  onCancelConfirm,
  onSimControl,
  onHwCommand,
  logsOpen,
  onToggleLogs,
  notice,
  onNotice,
  airMouse,
}: FlyViewProps) {
  const [swapped, setSwapped] = useState(false);
  const [pipCollapsed, setPipCollapsed] = useState(false);
  const [hudCollapsed, setHudCollapsed] = useState(false);
  const [show3D, setShow3D] = useState(false);
  const [cursorCoords, setCursorCoords] = useState<{ x: number; y: number; cellLabel?: string } | null>(null);
  const [clickPopup, setClickPopup] = useState<MapCoordEvent | null>(null);

  const readyForTakeoff = source === 'hardware' && hwConnected && Boolean(onboard?.ready) && !onboard?.busy;
  const warnCount = events.filter((e) => e.level === 'WARN' || e.level === 'ERROR').length;

  const mapNode = (isPip: boolean) => (
    <OccupancyGridMap
      map={map}
      droneX={drone.position.x}
      droneY={drone.position.y}
      droneYaw={drone.attitude.yaw}
      trajectory={trajectory}
      survivors={survivors}
      grid={arena?.grid ?? null}
      startPoint={arena?.entry ?? { x: 0, y: 0 }}
      startLabel="ENTRY / EXIT"
      nextWaypoint={nextWaypoint}
      plannedWaypoints={plan.waypoints}
      customOrigin={plan.customOrigin}
      compactControls={isPip}
      toolbarTopClass="top-3 right-3"
      onClearTrail={onClearTrail}
      onCursorMove={isPip ? undefined : setCursorCoords}
      onMapClick={isPip ? undefined : (pt) => setClickPopup(pt)}
      emptyHint={
        source === 'simulation'
          ? 'Awaiting /map_2d from FAST-LIO2 simulation. Press Start in Left Rail.'
          : 'Awaiting live /map_2d from onboard Jetson. Open Links in Left Rail.'
      }
      className="w-full h-full"
    />
  );

  return (
    <div className="relative flex-1 flex overflow-hidden min-h-0" style={{ background: '#F4F6F8' }}>
      {/* ── CENTER FULL-BLEED CANVAS STAGE ── */}
      <div className="relative flex-1 overflow-hidden min-w-0">
        {swapped ? (
          <CameraView mode={source} className="w-full h-full" />
        ) : show3D && source === 'simulation' ? (
          <Sim3DView
            drone={drone}
            trajectory={trajectory}
            arena={arena}
            survivors={survivors}
            nextWaypoint={nextWaypoint}
            className="w-full h-full"
          />
        ) : (
          mapNode(false)
        )}

        {/* Map Left-Click Popup Menu */}
        <AnimatePresence>
          {clickPopup && !swapped && !show3D && (
            <motion.div
              initial={{ opacity: 0, scale: 0.94 }}
              animate={{ opacity: 1, scale: 1 }}
              exit={{ opacity: 0, scale: 0.94 }}
              transition={{ duration: 0.12 }}
              className="glass-panel absolute z-30 rounded-lg p-2 w-52 space-y-1"
              style={{
                left: Math.min(Math.max(12, clickPopup.screenX - 90), 820),
                top: Math.max(12, clickPopup.screenY - 96),
                borderColor: '#0D9488',
              }}
            >
              <div className="flex items-center justify-between text-[9px] font-mono text-muted pb-1 border-b" style={{ borderColor: '#E2E8F0' }}>
                <span className="font-semibold text-[#0F172A]">
                  {clickPopup.cellLabel ? `CELL ${clickPopup.cellLabel} · ` : ''}
                  ({clickPopup.x.toFixed(1)}, {clickPopup.y.toFixed(1)}) m
                </span>
                <button type="button" onClick={() => setClickPopup(null)} className="text-muted hover:text-text">
                  <X size={11} />
                </button>
              </div>
              <button
                type="button"
                onClick={() => {
                  onAddWaypoint(clickPopup.x, clickPopup.y, 1.2, clickPopup.cellLabel ? `Cell ${clickPopup.cellLabel}` : undefined);
                  onNotice(`Pinned local target (${clickPopup.x.toFixed(1)}, ${clickPopup.y.toFixed(1)}) m — edit in Plan tab.`);
                  setClickPopup(null);
                }}
                className="w-full flex items-center gap-2 px-2 py-1.5 rounded text-[10px] font-mono font-semibold text-left hover:bg-[#EEF2F6]"
                style={{ color: '#0D9488' }}
              >
                <Navigation size={12} />
                Go To / Pin ({clickPopup.x.toFixed(1)}, {clickPopup.y.toFixed(1)})
              </button>
              <button
                type="button"
                onClick={() => {
                  onSetCustomOrigin({ x: clickPopup.x, y: clickPopup.y });
                  onNotice(`Set local GCS origin marker at (${clickPopup.x.toFixed(1)}, ${clickPopup.y.toFixed(1)}) m.`);
                  setClickPopup(null);
                }}
                className="w-full flex items-center gap-2 px-2 py-1.5 rounded text-[10px] font-mono text-left text-[#0F172A] hover:bg-[#EEF2F6]"
              >
                <Crosshair size={12} color="#475569" />
                Set Origin Here
              </button>
              {plan.customOrigin && (
                <button
                  type="button"
                  onClick={() => { onSetCustomOrigin(null); setClickPopup(null); }}
                  className="w-full flex items-center gap-2 px-2 py-1 rounded text-[9px] font-mono text-left text-muted hover:bg-[#EEF2F6]"
                >
                  <MapPin size={11} /> Reset Default Origin
                </button>
              )}
            </motion.div>
          )}
        </AnimatePresence>

        {/* ── FLOATING LEFT RAIL ── */}
        <div className="absolute left-3 top-1/2 -translate-y-1/2 z-20">
          <LeftRail
            source={source}
            canSwitchSource={canSwitchSource}
            onToggleSource={onToggleSource}
            simState={simState}
            simAvailable={simAvailable}
            hwConnected={hwConnected}
            armed={armed}
            readyForTakeoff={readyForTakeoff}
            show3D={show3D}
            onToggle3D={() => { setShow3D((v) => !v); setClickPopup(null); }}
            onOpenConnect={onOpenConnect}
            onRequestConfirm={onRequestConfirm}
            onSimControl={onSimControl}
            onHwCommand={onHwCommand}
            onNotice={onNotice}
          />
        </div>

        {/* ── BOTTOM-LEFT FLOATING CAMERA PIP CARD ── */}
        <div
          className="absolute left-3 z-20 transition-all duration-200"
          style={{ bottom: logsOpen ? 236 : 14 }}
        >
          <CameraPipCard
            swapped={swapped}
            collapsed={pipCollapsed}
            onToggleSwap={() => { setSwapped((v) => !v); setClickPopup(null); }}
            onToggleCollapse={() => setPipCollapsed((v) => !v)}
          >
            {swapped ? mapNode(true) : <CameraView mode={source} compact className="w-full h-full" />}
          </CameraPipCard>
        </div>

        {/* ── TOAST NOTICE ── */}
        <AnimatePresence>
          {notice && (
            <motion.div
              initial={{ opacity: 0, y: -8 }}
              animate={{ opacity: 1, y: 0 }}
              exit={{ opacity: 0, y: -8 }}
              className="glass-panel absolute top-3 left-1/2 -translate-x-1/2 z-30 px-3.5 py-1.5 rounded-full text-[10px] font-mono text-[#0F172A] border font-medium"
              style={{ borderColor: '#0D9488' }}
            >
              {notice}
            </motion.div>
          )}
        </AnimatePresence>

        {/* ── BOTTOM-CENTER CONTEXTUAL BAR ── */}
        <div
          className="absolute left-1/2 -translate-x-1/2 z-20 flex flex-col items-center gap-2 pointer-events-none transition-all duration-200"
          style={{ bottom: logsOpen ? 232 : 12 }}
        >
          <div className="pointer-events-auto">
            <SlideToConfirm action={pendingConfirm} onCancel={onCancelConfirm} />
          </div>

          <div className="flex items-center gap-2 pointer-events-auto">
            <div className="glass-panel rounded-full px-3 py-1 flex items-center gap-2 text-[10px] font-mono tabular-nums text-[#475569]">
              <Crosshair size={11} color="#0D9488" />
              {cursorCoords ? (
                <span>
                  X <strong className="text-[#0F172A]">{cursorCoords.x.toFixed(2)}</strong> m · Y{' '}
                  <strong className="text-[#0F172A]">{cursorCoords.y.toFixed(2)}</strong> m
                  {cursorCoords.cellLabel && <span className="text-[#0D9488] font-bold ml-1.5">[{cursorCoords.cellLabel}]</span>}
                </span>
              ) : (
                <span>LOCAL NED ORIGIN (0.00, 0.00)</span>
              )}
            </div>

            <button
              type="button"
              onClick={onToggleLogs}
              className="glass-panel rounded-full px-3 py-1 flex items-center gap-1.5 text-[10px] font-mono uppercase tracking-wider text-[#475569] hover:text-[#0F172A]"
            >
              <Terminal size={11} color={warnCount > 0 ? '#D97706' : '#64748B'} />
              <span>Console</span>
              <span className="px-1.5 rounded-full text-[9px] tabular-nums font-bold" style={{ background: '#EEF2F6', color: warnCount > 0 ? '#B45309' : '#475569' }}>
                {events.length}
              </span>
              {logsOpen ? <ChevronDown size={11} /> : <ChevronUp size={11} />}
            </button>
          </div>
        </div>

        {/* ── COLLAPSIBLE MAVLINK / ROS CONSOLE DRAWER ── */}
        <AnimatePresence>
          {logsOpen && (
            <motion.div
              initial={{ height: 0, opacity: 0 }}
              animate={{ height: 220, opacity: 1 }}
              exit={{ height: 0, opacity: 0 }}
              transition={{ duration: 0.2, ease: 'easeOut' }}
              className="glass-panel absolute bottom-0 inset-x-0 z-25 border-t border-l-0 border-r-0 border-b-0 flex flex-col overflow-hidden"
              style={{ borderColor: '#E2E8F0', background: '#FFFFFF' }}
            >
              <div className="flex items-center justify-between px-3 py-1.5 border-b text-[10px] font-mono uppercase tracking-widest text-[#475569]" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
                <span className="flex items-center gap-2 font-semibold">
                  <Terminal size={11} color="#0D9488" />
                  MAVLINK / ROS CONSOLE &amp; EVENT STREAM
                </span>
                <button type="button" onClick={onToggleLogs} className="text-muted hover:text-text flex items-center gap-1">
                  CLOSE <ChevronDown size={12} />
                </button>
              </div>
              <div className="flex-1 min-h-0 px-2 py-1 overflow-hidden">
                <EventTimeline events={events} maxHeight="100%" />
              </div>
            </motion.div>
          )}
        </AnimatePresence>
      </div>

      {/* ── RIGHT COLLAPSIBLE HUD & TELEMETRY PANEL ── */}
      <RightHudPanel
        source={source}
        collapsed={hudCollapsed}
        onToggleCollapse={() => setHudCollapsed((v) => !v)}
        drone={drone}
        missionState={missionState}
        missionPhases={missionPhases}
        missionTimer={missionTimer}
        autonomy={autonomy}
        survivors={survivors}
        health={health}
        clearance={clearance}
        clearanceMin={clearanceMin}
        onboard={onboard}
        airMouse={airMouse}
      />
    </div>
  );
});

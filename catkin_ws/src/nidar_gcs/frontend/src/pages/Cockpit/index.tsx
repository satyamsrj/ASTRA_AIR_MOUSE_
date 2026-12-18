import { useCallback, useEffect, useState } from 'react';
import {
  useSimulationStore,
  useHardwareStore,
} from '@/store';
import { useSimulationBackend, SIM_API_BASE } from '@/hooks/useSimulationBackend';
import { useHardwareBackend } from '@/hooks/useHardwareBackend';
import { useAirMouse } from '@/hooks/useAirMouse';
import { SimulationProvider } from '@/providers/SimulationProvider';
import { ConnectDroneModal } from '@/components/hardware/ConnectDroneModal';
import { AirMouseOverlay } from '@/components/airmouse/AirMouseOverlay';
import { TopBar } from '@/components/cockpit/TopBar';
import { FlyView } from '@/components/cockpit/FlyView';
import { PlanView } from '@/components/cockpit/PlanView';
import { AnalyzeView } from '@/components/cockpit/AnalyzeView';
import { SettingsView } from '@/components/cockpit/SettingsView';
import {
  useMissionPlan,
  type CockpitView,
  type DataSource,
} from '@/components/cockpit/cockpitTypes';
import type { PendingConfirmation } from '@/components/shared';

const simProvider = new SimulationProvider(SIM_API_BASE);

function SimBackendMount() {
  useSimulationBackend();
  return null;
}

function HwBackendMount() {
  useHardwareBackend();
  return null;
}

export interface CockpitProps {
  initialSource?: DataSource;
}

export default function Cockpit({ initialSource }: CockpitProps) {
  const [source, setSource] = useState<DataSource>(initialSource ?? 'hardware');
  const [view, setView] = useState<CockpitView>('fly');
  const [simAvailable, setSimAvailable] = useState(true);
  const [logsOpen, setLogsOpen] = useState(false);
  const [pendingConfirm, setPendingConfirm] = useState<PendingConfirmation | null>(null);
  const [notice, setNotice] = useState<string | null>(null);

  const airMouse = useAirMouse(false);
  const {
    plan,
    addWaypoint,
    updateWaypoint,
    removeWaypoint,
    clearWaypoints,
    setCustomOrigin,
    replacePlan,
  } = useMissionPlan();

  useEffect(() => {
    if (initialSource) setSource(initialSource);
  }, [initialSource]);

  useEffect(() => {
    fetch(`${SIM_API_BASE}/api/system/status`)
      .then((r) => (r.ok ? r.json() : null))
      .then((d) => {
        if (d && typeof d.sim_available === 'boolean') {
          setSimAvailable(d.sim_available);
          if (!initialSource && d.sim_available) {
            setSource('simulation');
          }
        }
      })
      .catch(() => {});
  }, [initialSource]);

  const showNotice = useCallback((msg: string) => {
    setNotice(msg);
  }, []);

  useEffect(() => {
    if (!notice) return;
    const t = window.setTimeout(() => setNotice(null), 4200);
    return () => window.clearTimeout(t);
  }, [notice]);

  // Simulation store selectors
  const simDrone        = useSimulationStore((s) => s.drone);
  const simMissionState = useSimulationStore((s) => s.missionState);
  const simPhases       = useSimulationStore((s) => s.missionPhases);
  const simTimer        = useSimulationStore((s) => s.missionTimer);
  const simAutonomy     = useSimulationStore((s) => s.autonomy);
  const simSurvivors    = useSimulationStore((s) => s.survivors);
  const simHealth       = useSimulationStore((s) => s.health);
  const simEvents       = useSimulationStore((s) => s.events);
  const simMap          = useSimulationStore((s) => s.map);
  const simTraj         = useSimulationStore((s) => s.trajectory);
  const simArena        = useSimulationStore((s) => s.arena);
  const simClearance    = useSimulationStore((s) => s.clearance);
  const simClearanceMin = useSimulationStore((s) => s.clearanceMin);
  const simNextWp       = useSimulationStore((s) => s.nextWaypoint);
  const simConfig       = useSimulationStore((s) => s.simConfig);
  const simClearTraj    = useSimulationStore((s) => s.clearTrajectory);

  // Hardware store selectors
  const hwDrone         = useHardwareStore((s) => s.drone);
  const hwMissionState  = useHardwareStore((s) => s.missionState);
  const hwPhases        = useHardwareStore((s) => s.missionPhases);
  const hwTimer         = useHardwareStore((s) => s.missionTimer);
  const hwAutonomy      = useHardwareStore((s) => s.autonomy);
  const hwSurvivors     = useHardwareStore((s) => s.survivors);
  const hwHealth        = useHardwareStore((s) => s.health);
  const hwEvents        = useHardwareStore((s) => s.events);
  const hwMap           = useHardwareStore((s) => s.map);
  const hwTraj          = useHardwareStore((s) => s.trajectory);
  const hwArena         = useHardwareStore((s) => s.arena);
  const hwClearance     = useHardwareStore((s) => s.clearance);
  const hwClearanceMin  = useHardwareStore((s) => s.clearanceMin);
  const hwState         = useHardwareStore((s) => s.hwConnectionState);
  const hwLinks         = useHardwareStore((s) => s.links);
  const hwArmed         = useHardwareStore((s) => s.armed);
  const hwOnboard       = useHardwareStore((s) => s.onboard);
  const isConnectOpen   = useHardwareStore((s) => s.isConnectModalOpen);
  const setConnectOpen  = useHardwareStore((s) => s.setConnectModalOpen);
  const hwSendCommand   = useHardwareStore((s) => s.sendCommand);
  const hwDisconnect    = useHardwareStore((s) => s.disconnectDrone);
  const hwClearTraj     = useHardwareStore((s) => s.clearTrajectory);

  const isHw = source === 'hardware';
  const drone        = isHw ? hwDrone : simDrone;
  const missionState = isHw ? hwMissionState : simMissionState;
  const phases       = isHw ? hwPhases : simPhases;
  const timer        = isHw ? hwTimer : simTimer;
  const autonomy     = isHw ? hwAutonomy : simAutonomy;
  const survivors    = isHw ? hwSurvivors : simSurvivors;
  const health       = isHw ? hwHealth : simHealth;
  const events       = isHw ? hwEvents : simEvents;
  const map          = isHw ? hwMap : simMap;
  const trajectory   = isHw ? hwTraj : simTraj;
  const arena        = isHw ? hwArena : simArena;
  const clearance    = isHw ? hwClearance : simClearance;
  const clearanceMin = isHw ? hwClearanceMin : simClearanceMin;
  const nextWaypoint = isHw ? null : simNextWp;
  const clearTrail   = isHw ? hwClearTraj : simClearTraj;

  const canSwitchSource = isHw ? !hwArmed : simConfig.state === 'STOPPED';

  const handleSimControl = useCallback(
    (action: 'start' | 'pause' | 'reset') => {
      if (action === 'start') {
        void simProvider.sendSimControl('start', { scenario: simConfig.scenario });
      } else {
        void simProvider.sendSimControl(action);
      }
    },
    [simConfig.scenario]
  );

  const handleHwCommand = useCallback(
    (action: 'takeoff' | 'land' | 'abort') => {
      void hwSendCommand(action);
    },
    [hwSendCommand]
  );

  const handleEmergencyStop = useCallback(() => {
    if (isHw) {
      void hwSendCommand('abort');
      showNotice('EMERGENCY ABORT SENT TO ONBOARD COMMANDER / PX4 AUTO.LAND');
    } else {
      void simProvider.triggerAbort();
      showNotice('SIMULATION EMERGENCY ABORT / AUTO.LAND TRIGGERED');
    }
  }, [isHw, hwSendCommand, showNotice]);

  return (
    <div
      className="flex flex-col h-screen w-screen overflow-hidden"
      style={{ background: '#F4F6F8', color: '#0F172A', fontFamily: 'IBM Plex Sans, sans-serif' }}
    >
      {source === 'simulation' ? <SimBackendMount /> : <HwBackendMount />}

      <TopBar
        view={view}
        onChangeView={setView}
        source={source}
        drone={drone}
        health={health}
        missionState={missionState}
        clearance={clearance}
        clearanceMin={clearanceMin}
        events={events}
        simState={simConfig.state}
        simAvailable={simAvailable}
        hwState={hwState}
        links={hwLinks}
        armed={hwArmed}
        onboard={hwOnboard}
        logsOpen={logsOpen}
        onToggleLogs={() => setLogsOpen((v) => !v)}
        onRequestConfirm={setPendingConfirm}
        onEmergencyStop={handleEmergencyStop}
        onOpenConnect={() => setConnectOpen(true)}
        onDisconnectHw={() => void hwDisconnect()}
        onSimControl={handleSimControl}
        onNotice={showNotice}
      />

      {view === 'fly' && (
        <FlyView
          source={source}
          canSwitchSource={canSwitchSource}
          onToggleSource={() => {
            if (!canSwitchSource) {
              showNotice('Stop vehicle/simulation before switching operating source.');
              return;
            }
            setSource((s) => (s === 'simulation' ? 'hardware' : 'simulation'));
          }}
          drone={drone}
          map={map}
          trajectory={trajectory}
          survivors={survivors}
          arena={arena}
          nextWaypoint={nextWaypoint}
          missionState={missionState}
          missionPhases={phases}
          missionTimer={timer}
          autonomy={autonomy}
          health={health}
          clearance={clearance}
          clearanceMin={clearanceMin}
          events={events}
          simState={simConfig.state}
          simAvailable={simAvailable}
          hwConnected={hwState === 'CONNECTED'}
          armed={hwArmed}
          onboard={hwOnboard}
          plan={plan}
          onAddWaypoint={addWaypoint}
          onSetCustomOrigin={setCustomOrigin}
          onClearTrail={clearTrail}
          onOpenConnect={() => setConnectOpen(true)}
          pendingConfirm={pendingConfirm}
          onRequestConfirm={setPendingConfirm}
          onCancelConfirm={() => setPendingConfirm(null)}
          onSimControl={handleSimControl}
          onHwCommand={handleHwCommand}
          logsOpen={logsOpen}
          onToggleLogs={() => setLogsOpen((v) => !v)}
          notice={notice}
          onNotice={showNotice}
          airMouse={airMouse}
        />
      )}

      {view === 'plan' && (
        <PlanView
          arena={arena}
          map={map}
          drone={drone}
          trajectory={trajectory}
          survivors={survivors}
          plan={plan}
          onAddWaypoint={addWaypoint}
          onUpdateWaypoint={updateWaypoint}
          onRemoveWaypoint={removeWaypoint}
          onClearWaypoints={clearWaypoints}
          onSetCustomOrigin={setCustomOrigin}
          onReplacePlan={replacePlan}
        />
      )}

      {view === 'analyze' && (
        <AnalyzeView
          source={source}
          drone={drone}
          clearance={clearance}
          health={health}
          events={events}
        />
      )}

      {view === 'settings' && (
        <SettingsView
          source={source}
          canSwitchSource={canSwitchSource}
          onChangeSource={setSource}
          links={hwLinks}
          onOpenConnectModal={() => setConnectOpen(true)}
        />
      )}

      <ConnectDroneModal isOpen={isConnectOpen} onClose={() => setConnectOpen(false)} />

      <AirMouseOverlay
        isActive={airMouse.isActive}
        subscribeCursor={airMouse.subscribeCursor}
      />
    </div>
  );
}

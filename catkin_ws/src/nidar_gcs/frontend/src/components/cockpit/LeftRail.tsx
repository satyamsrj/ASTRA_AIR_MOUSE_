import { memo } from 'react';
import {
  Box, Home, Pause, Play, PlaneLanding, PlaneTakeoff, Radio, Wifi,
} from 'lucide-react';
import type { DataSource } from './cockpitTypes';
import type { PendingConfirmation } from '@/components/shared';

interface LeftRailProps {
  source: DataSource;
  canSwitchSource: boolean;
  onToggleSource: () => void;
  simState: string;
  simAvailable: boolean;
  hwConnected: boolean;
  armed: boolean;
  readyForTakeoff: boolean;
  show3D: boolean;
  onToggle3D: () => void;
  onOpenConnect: () => void;
  onRequestConfirm: (c: PendingConfirmation) => void;
  onSimControl: (action: 'start' | 'pause' | 'reset') => void;
  onHwCommand: (action: 'takeoff' | 'land' | 'abort') => void;
  onNotice?: (msg: string) => void;
}

export const LeftRail = memo(function LeftRail({
  source,
  canSwitchSource,
  onToggleSource,
  simState,
  simAvailable,
  hwConnected,
  armed,
  readyForTakeoff,
  show3D,
  onToggle3D,
  onOpenConnect,
  onRequestConfirm,
  onSimControl,
  onHwCommand,
  onNotice,
}: LeftRailProps) {
  const isHw = source === 'hardware';
  const simRunning = simState === 'RUNNING' || simState === 'PAUSED' || simState === 'STARTING';
  const airborne = isHw ? armed : simState === 'RUNNING';

  const railBtn = (
    key: string,
    icon: React.ReactNode,
    label: string,
    onClick: () => void,
    opts?: { accent?: string; active?: boolean; disabled?: boolean; title?: string }
  ) => {
    const color = opts?.disabled ? '#94A3B8' : opts?.accent ?? '#475569';
    return (
      <button
        key={key}
        type="button"
        onClick={onClick}
        disabled={opts?.disabled}
        title={opts?.title ?? label}
        className="w-12 h-12 rounded-lg flex flex-col items-center justify-center gap-0.5 transition-all border disabled:cursor-not-allowed disabled:opacity-45 hover:bg-[#EEF2F6]"
        style={{
          background: opts?.active ? 'rgba(13, 148, 136, 0.10)' : '#FFFFFF',
          borderColor: opts?.active ? '#0D9488' : '#E2E8F0',
          color,
        }}
      >
        {icon}
        <span className="text-[8px] font-mono font-semibold tracking-wider uppercase leading-none">{label}</span>
      </button>
    );
  };

  return (
    <aside className="glass-panel rounded-xl p-1.5 flex flex-col items-center gap-1.5">
      {/* 1. Primary Flight Action: morphs Takeoff -> Land cleanly */}
      {!airborne
        ? railBtn(
            'takeoff',
            <PlaneTakeoff size={18} />,
            isHw ? 'Takeoff' : 'Start',
            () => {
              if (isHw) {
                if (!hwConnected) {
                  onOpenConnect();
                  return;
                }
                if (!readyForTakeoff) {
                  onNotice?.('Onboard commander reports preflight checks incomplete. Check Checks tab.');
                  return;
                }
                onRequestConfirm({
                  id: 'rail-takeoff',
                  label: 'CONFIRM TAKEOFF',
                  detail: 'Arms motors -> AUTO.TAKEOFF -> Autonomous mission tree',
                  severity: 'nav',
                  onConfirm: () => onHwCommand('takeoff'),
                });
              } else {
                if (!simAvailable) {
                  onNotice?.('Gazebo/PX4 SITL requires Ubuntu/Docker ROS runtime (python run.py gcs).');
                }
                onRequestConfirm({
                  id: 'rail-sim-start',
                  label: 'START SIMULATION STACK',
                  detail: 'Launches Gazebo + PX4 SITL + FAST-LIO2 + FUEL autonomous exploration',
                  severity: 'nav',
                  onConfirm: () => onSimControl('start'),
                });
              }
            },
            {
              accent: isHw ? (readyForTakeoff ? '#059669' : '#0D9488') : '#059669',
              title: isHw ? 'Takeoff (triggers Slide-to-Confirm)' : 'Start Simulation Stack',
            }
          )
        : railBtn(
            'land',
            <PlaneLanding size={18} />,
            'Land',
            () => {
              onRequestConfirm({
                id: 'rail-land',
                label: 'CONFIRM LAND NOW',
                detail: 'Commands immediate PX4 AUTO.LAND in place',
                severity: 'caution',
                onConfirm: () => (isHw ? onHwCommand('land') : onSimControl('reset')),
              });
            },
            { accent: '#D97706', active: true, title: 'Land vehicle immediately' }
          )}

      {/* 2. Return to Origin / Reset */}
      {railBtn(
        'rto',
        <Home size={18} />,
        isHw ? 'RTO' : 'Reset',
        () => {
          onRequestConfirm({
            id: 'rail-rto',
            label: isHw ? 'RETURN TO ORIGIN / ABORT' : 'RESET SIMULATION',
            detail: isHw
              ? 'Stops autonomous mission and triggers brake/return/land sequence'
              : 'Stops Gazebo, PX4 SITL, FAST-LIO2 and resets mission state',
            severity: 'caution',
            onConfirm: () => (isHw ? onHwCommand('abort') : onSimControl('reset')),
          });
        },
        {
          accent: '#475569',
          disabled: isHw ? !hwConnected : false,
          title: isHw ? 'Return to Origin / Safe Abort' : 'Stop & reset simulation',
        }
      )}

      {/* 3. Pause / Hold */}
      {railBtn(
        'hold',
        simState === 'PAUSED' ? <Play size={18} /> : <Pause size={18} />,
        simState === 'PAUSED' ? 'Resume' : 'Hold',
        () => {
          if (!isHw) {
            if (!simRunning) {
              onNotice?.('Start the simulation before pausing physics.');
              return;
            }
            onSimControl('pause');
          } else {
            onNotice?.('Position Hold requested: onboard commander maintains local VIO hover.');
          }
        },
        {
          active: simState === 'PAUSED',
          accent: simState === 'PAUSED' ? '#D97706' : '#475569',
          disabled: isHw && !hwConnected,
          title: isHw ? 'Hold position in place' : (simState === 'PAUSED' ? 'Resume Gazebo physics' : 'Pause Gazebo physics'),
        }
      )}

      {/* 4. Link / 3D Stage */}
      {isHw
        ? railBtn(
            'connect',
            <Wifi size={18} />,
            hwConnected ? 'Links' : 'Connect',
            onOpenConnect,
            {
              accent: hwConnected ? '#059669' : '#0D9488',
              active: !hwConnected,
              title: 'Open Wi-Fi ROS & Telemetry Radio Connection Dialog',
            }
          )
        : railBtn(
            'view3d',
            <Box size={18} />,
            show3D ? '2D Map' : '3D Sim',
            onToggle3D,
            {
              active: show3D,
              accent: '#0D9488',
              title: 'Switch Center Canvas between 2D Occupancy Grid & 3D Tactical Arena',
            }
          )}

      {/* 5. Sim / Hardware Source Toggle (only when disarmed/stopped) */}
      {canSwitchSource &&
        railBtn(
          'src',
          <Radio size={18} />,
          isHw ? 'To Sim' : 'To HW',
          onToggleSource,
          {
            accent: '#0D9488',
            title: isHw ? 'Switch OffGrid GCS telemetry source to Simulation' : 'Switch OffGrid GCS telemetry source to Real Hardware',
          }
        )}
    </aside>
  );
});

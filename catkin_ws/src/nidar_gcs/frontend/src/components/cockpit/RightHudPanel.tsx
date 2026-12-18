import { memo, useEffect, useState } from 'react';
import {
  ChevronLeft, ChevronRight, Gamepad2, ShieldCheck, Activity, MousePointer,
} from 'lucide-react';
import {
  AttitudeHUD, MissionStateTracker, SystemHealthRow,
} from '@/components/shared';
import { WallClearancePanel } from '@/components/shared/WallClearancePanel';
import { AirMouseDashboard } from '@/components/airmouse/AirMouseDashboard';
import type { DataSource } from './cockpitTypes';
import type {
  DroneState, MissionPhase, MissionState, Survivor, SystemHealth, WallClearance, AutonomyInfo,
} from '@/types';
import type { OnboardStatus } from '@/store';
import type { useAirMouse } from '@/hooks/useAirMouse';

interface RightHudPanelProps {
  source: DataSource;
  collapsed: boolean;
  onToggleCollapse: () => void;
  drone: DroneState;
  missionState: MissionState;
  missionPhases: MissionPhase[];
  missionTimer: number;
  autonomy: AutonomyInfo;
  survivors: Survivor[];
  health: SystemHealth;
  clearance: WallClearance | null;
  clearanceMin: number | null;
  onboard?: OnboardStatus | null;
  airMouse: ReturnType<typeof useAirMouse>;
}

type RightTab = 'flight' | 'checks' | 'manual';

export const RightHudPanel = memo(function RightHudPanel({
  source,
  collapsed,
  onToggleCollapse,
  drone,
  missionState,
  missionPhases,
  missionTimer,
  autonomy,
  survivors,
  health,
  clearance,
  clearanceMin,
  onboard,
  airMouse,
}: RightHudPanelProps) {
  const [tab, setTab] = useState<RightTab>('flight');
  const [pressedKey, setPressedKey] = useState<string | null>(null);

  useEffect(() => {
    if (tab !== 'manual') return;
    const onDown = (e: KeyboardEvent) => {
      const k = e.key.toUpperCase();
      if (['W', 'A', 'S', 'D', 'Q', 'E'].includes(k)) setPressedKey(k);
    };
    const onUp = () => setPressedKey(null);
    window.addEventListener('keydown', onDown);
    window.addEventListener('keyup', onUp);
    return () => {
      window.removeEventListener('keydown', onDown);
      window.removeEventListener('keyup', onUp);
    };
  }, [tab]);

  const mins = Math.floor(missionTimer / 60).toString().padStart(2, '0');
  const secs = (missionTimer % 60).toString().padStart(2, '0');
  const speed = drone.velocity.x !== null && drone.velocity.y !== null
    ? Math.hypot(drone.velocity.x, drone.velocity.y)
    : null;
  const altStr = drone.position.z !== null ? `${drone.position.z.toFixed(2)}` : '--';
  const spdStr = speed !== null ? `${speed.toFixed(2)}` : '--';
  const xyStr = drone.position.x !== null && drone.position.y !== null
    ? `${drone.position.x.toFixed(1)}, ${drone.position.y.toFixed(1)}`
    : '--, --';
  const clrStr = clearance?.fresh && clearance.d !== null ? `${clearance.d.toFixed(2)}` : '--';
  const batVStr = drone.battery.voltage !== null ? `${drone.battery.voltage.toFixed(1)}` : '--';

  const metrics: { label: string; value: string; unit?: string; color?: string }[] = [
    { label: 'ALTITUDE',  value: altStr, unit: 'm',   color: '#0D9488' },
    { label: 'GND SPEED', value: spdStr, unit: 'm/s', color: '#0F172A' },
    { label: 'LOCAL X/Y', value: xyStr,  unit: 'm',   color: '#0F172A' },
    { label: 'CLEARANCE', value: clrStr, unit: 'm',   color: '#059669' },
    { label: 'FLIGHT TIME', value: `${mins}:${secs}`, color: '#0F172A' },
    { label: 'BATTERY',   value: batVStr, unit: 'V',  color: '#D97706' },
  ];

  return (
    <div className="relative flex items-stretch shrink-0 z-20">
      {/* Collapse Chevron Tab */}
      <button
        type="button"
        onClick={onToggleCollapse}
        title={collapsed ? 'Expand Telemetry HUD' : 'Collapse Telemetry HUD to maximize map'}
        className="glass-panel absolute -left-6 top-3 w-6 h-12 rounded-l-lg flex items-center justify-center text-[#475569] hover:text-[#0F172A] border-r-0"
      >
        {collapsed ? <ChevronLeft size={14} /> : <ChevronRight size={14} />}
      </button>

      {!collapsed && (
        <aside
          className="w-[284px] h-full flex flex-col overflow-hidden border-l"
          style={{ background: '#FFFFFF', borderColor: '#E2E8F0' }}
        >
          {/* Top: Compact SVG Attitude Indicator + Heading Tape */}
          <AttitudeHUD
            attitude={drone.attitude}
            position={drone.position}
            velocity={drone.velocity}
            accent="#0D9488"
          />

          {/* Middle: 2×3 Telemetry Grid (tabular-nums) */}
          <div className="grid grid-cols-2 gap-px border-b" style={{ borderColor: '#E2E8F0', background: '#E2E8F0' }}>
            {metrics.map((m) => (
              <div key={m.label} className="px-2.5 py-2" style={{ background: '#FFFFFF' }}>
                <div className="text-[9px] font-mono tracking-wider uppercase text-muted">{m.label}</div>
                <div className="text-[13px] font-mono font-semibold tabular-nums mt-0.5 truncate" style={{ color: m.color }}>
                  {m.value}
                  {m.unit && m.value !== '--' && m.value !== '--, --' && (
                    <span className="text-[10px] text-muted font-normal ml-0.5">{m.unit}</span>
                  )}
                </div>
              </div>
            ))}
          </div>

          {/* Sub-panel Tabs: Flight / Checks / Manual */}
          <div className="grid grid-cols-3 border-b shrink-0" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
            {[
              { id: 'flight' as const, label: 'FLIGHT', icon: <Activity size={10} /> },
              { id: 'checks' as const, label: 'CHECKS', icon: <ShieldCheck size={10} /> },
              { id: 'manual' as const, label: 'MANUAL', icon: <Gamepad2 size={10} /> },
            ].map((t) => {
              const active = tab === t.id;
              return (
                <button
                  key={t.id}
                  type="button"
                  onClick={() => setTab(t.id)}
                  className="flex items-center justify-center gap-1 py-1.5 text-[9px] font-mono tracking-wider uppercase transition-colors border-b-2 font-semibold"
                  style={{
                    color: active ? '#0D9488' : '#64748B',
                    borderBottomColor: active ? '#0D9488' : 'transparent',
                    background: active ? '#FFFFFF' : 'transparent',
                  }}
                >
                  {t.icon}
                  {t.label}
                </button>
              );
            })}
          </div>

          {/* Scrollable Sub-panel Body */}
          <div className="flex-1 overflow-y-auto min-h-0 bg-white">
            {tab === 'flight' && (
              <div className="divide-y" style={{ borderColor: '#E2E8F0' }}>
                <div className="p-3 space-y-1.5 font-mono">
                  <div className="flex items-center justify-between text-[10px]">
                    <span className="text-muted uppercase font-semibold">MISSION PHASE</span>
                    <span className="font-bold" style={{ color: '#D97706' }}>{missionState}</span>
                  </div>
                  <div className="text-[10px] text-[#0F172A] truncate">
                    Target: <span className="font-semibold text-[#0D9488]">{autonomy.currentTarget}</span>
                  </div>
                  <p className="text-[9px] text-muted leading-snug">{autonomy.reason}</p>
                  <div className="pt-1">
                    <MissionStateTracker phases={missionPhases} current={missionState} />
                  </div>
                </div>

                <WallClearancePanel clearance={clearance} minD={clearanceMin} />

                <div className="p-3">
                  <div className="flex items-center justify-between text-[10px] font-mono uppercase mb-2">
                    <span className="text-[#475569] font-semibold">SURVIVORS</span>
                    <span className="font-bold" style={{ color: survivors.length ? '#059669' : '#64748B' }}>
                      {String(survivors.length).padStart(2, '0')} / 06
                    </span>
                  </div>
                  {survivors.length === 0 ? (
                    <div className="text-[9px] font-mono text-muted">NO SURVIVORS TAGGED</div>
                  ) : (
                    <div className="space-y-1.5">
                      {survivors.map((s) => (
                        <div key={s.id} className="p-2 rounded border text-[10px] font-mono flex items-center justify-between" style={{ borderColor: 'rgba(5,150,105,0.35)', background: 'rgba(5,150,105,0.08)' }}>
                          <span className="font-semibold" style={{ color: '#059669' }}>#{s.id} · {s.gridLabel}</span>
                          <span className="text-[#475569]">{s.confidence.toFixed(0)}%</span>
                        </div>
                      ))}
                    </div>
                  )}
                </div>
              </div>
            )}

            {tab === 'checks' && (
              <div className="p-3 space-y-3">
                {source === 'hardware' && onboard && onboard.checks && onboard.checks.length > 0 && (
                  <div className="space-y-1">
                    <div className="text-[10px] font-mono uppercase text-[#475569] font-semibold mb-1">
                      ONBOARD PRE-FLIGHT ({onboard.checks.filter((c) => c.ok).length}/{onboard.checks.length})
                    </div>
                    {onboard.checks.map((c) => (
                      <div key={c.id} className="flex items-start justify-between gap-2 text-[10px] font-mono py-1 border-b" style={{ borderColor: '#E2E8F0' }}>
                        <span className={c.ok ? 'text-muted' : 'text-[#0F172A] font-medium'}>{c.label}</span>
                        <span className="font-bold" style={{ color: c.ok ? '#059669' : '#DC2626' }}>{c.ok ? 'PASS' : 'FAIL'}</span>
                      </div>
                    ))}
                  </div>
                )}
                <div>
                  <div className="text-[10px] font-mono uppercase text-[#475569] font-semibold mb-1">
                    SUBSYSTEM HEALTH
                  </div>
                  {Object.values(health).map((sub) => (
                    <SystemHealthRow key={sub.name} subsystem={sub} />
                  ))}
                </div>
              </div>
            )}

            {tab === 'manual' && (
              <div className="flex flex-col h-full">
                <div className="p-3 border-b space-y-2" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
                  <div className="flex items-center justify-between text-[9px] font-mono uppercase">
                    <span className="text-[#475569] font-semibold">MANUAL WASD / ASSIST</span>
                    <button
                      type="button"
                      onClick={() => (airMouse.isActive ? airMouse.stopAirMouse() : airMouse.startAirMouse())}
                      className="flex items-center gap-1 px-2 py-0.5 rounded border text-[9px] font-bold"
                      style={
                        airMouse.isActive
                          ? { borderColor: '#0D9488', background: 'rgba(13,148,136,0.12)', color: '#0D9488' }
                          : { borderColor: '#CBD5E1', background: '#FFFFFF', color: '#475569' }
                      }
                    >
                      <MousePointer size={9} />
                      ASSIST: {airMouse.isActive ? 'ON' : 'OFF'}
                    </button>
                  </div>
                  <div className="grid grid-cols-3 gap-1 max-w-[140px] mx-auto text-[10px] font-mono">
                    {['Q', 'W', 'E', 'A', 'S', 'D'].map((k) => {
                      const active = pressedKey === k;
                      return (
                        <div
                          key={k}
                          className="h-7 rounded border flex items-center justify-center font-bold"
                          style={{
                            borderColor: active ? '#0D9488' : '#CBD5E1',
                            background: active ? 'rgba(13,148,136,0.14)' : '#FFFFFF',
                            color: active ? '#0D9488' : '#64748B',
                          }}
                        >
                          {k}
                        </div>
                      );
                    })}
                  </div>
                </div>
                <div className="flex-1 min-h-0">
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
                </div>
              </div>
            )}
          </div>
        </aside>
      )}
    </div>
  );
});

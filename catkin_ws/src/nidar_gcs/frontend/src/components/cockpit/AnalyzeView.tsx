import { memo, useState } from 'react';
import { FileUp, LineChart as LineChartIcon, Terminal } from 'lucide-react';
import { EventTimeline, SystemHealthRow, TelemetryCharts } from '@/components/shared';
import type { DataSource } from './cockpitTypes';
import type { DroneState, MissionEvent, SystemHealth, WallClearance } from '@/types';

interface AnalyzeViewProps {
  source: DataSource;
  drone: DroneState;
  clearance: WallClearance | null;
  health: SystemHealth;
  events: MissionEvent[];
}

export const AnalyzeView = memo(function AnalyzeView({
  source,
  drone,
  clearance,
  health,
  events,
}: AnalyzeViewProps) {
  const [logSummary, setLogSummary] = useState<{ name: string; lines: number; preview: string[] } | null>(null);

  const handleLoadFlightLog = (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      const text = typeof reader.result === 'string' ? reader.result : '';
      const lines = text.split(/\r?\n/).filter(Boolean);
      setLogSummary({
        name: `${file.name} (${(file.size / 1024).toFixed(1)} KB)`,
        lines: lines.length,
        preview: lines.slice(0, 12),
      });
    };
    reader.readAsText(file.slice(0, 65536));
  };

  return (
    <div className="flex-1 flex overflow-hidden min-h-0 p-3 gap-3" style={{ background: '#F4F6F8' }}>
      {/* Left: Live Telemetry Curves & Plots */}
      <div className="flex-1 flex flex-col gap-3 min-w-0 min-h-0">
        <div className="flex items-center justify-between px-1">
          <div className="flex items-center gap-2 text-xs font-mono uppercase tracking-wider text-[#0F172A] font-semibold">
            <LineChartIcon size={14} color="#0D9488" />
            REAL-TIME TELEMETRY &amp; VIO / ATTITUDE INSPECTOR ({source.toUpperCase()})
          </div>
          <label
            className="flex items-center gap-1.5 px-3 py-1 rounded-md border text-[10px] font-mono font-semibold uppercase cursor-pointer hover:bg-[#EEF2F6] transition-colors"
            style={{ borderColor: '#E2E8F0', background: '#FFFFFF', color: '#475569' }}
          >
            <FileUp size={12} color="#0D9488" />
            Inspect CSV / .ulg Header
            <input type="file" accept=".ulg,.csv,.log,.txt" className="hidden" onChange={handleLoadFlightLog} />
          </label>
        </div>

        <div className="flex-1 min-h-0">
          <TelemetryCharts drone={drone} clearance={clearance} accent="#0D9488" />
        </div>

        {logSummary && (
          <div className="glass-panel rounded-lg p-3 max-h-40 overflow-y-auto font-mono text-[10px]">
            <div className="flex justify-between text-[#0D9488] font-bold mb-1">
              <span>LOADED FILE: {logSummary.name}</span>
              <button type="button" onClick={() => setLogSummary(null)} className="text-muted hover:text-text">✕</button>
            </div>
            <pre className="text-[#475569] whitespace-pre-wrap text-[9px] leading-relaxed">
              {logSummary.preview.join('\n')}
            </pre>
          </div>
        )}
      </div>

      {/* Right: MAVLink / ROS Subsystem Matrix + Event Inspector */}
      <div className="w-[380px] flex flex-col gap-3 min-h-0">
        <div className="glass-panel rounded-lg p-3">
          <div className="text-[10px] font-mono font-bold uppercase tracking-widest text-muted mb-2">
            SUBSYSTEM LINK MATRIX
          </div>
          {Object.values(health).map((sub) => (
            <SystemHealthRow key={sub.name} subsystem={sub} />
          ))}
        </div>

        <div className="glass-panel rounded-lg flex-1 flex flex-col overflow-hidden min-h-0">
          <div className="px-3 py-2 border-b flex items-center gap-2 text-[10px] font-mono font-bold uppercase tracking-widest text-[#475569]" style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}>
            <Terminal size={12} color="#0D9488" />
            MAVLINK / ROS MESSAGE STREAM ({events.length})
          </div>
          <div className="flex-1 min-h-0 p-1.5 overflow-hidden bg-white">
            <EventTimeline events={events} maxHeight="100%" />
          </div>
        </div>
      </div>
    </div>
  );
});

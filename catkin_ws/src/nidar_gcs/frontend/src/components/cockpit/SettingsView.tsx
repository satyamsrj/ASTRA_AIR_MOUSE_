import { memo, useEffect, useState } from 'react';
import { Camera, Cpu, Radio, RefreshCw, Server, Wifi } from 'lucide-react';
import { API_BASE } from '@/services/apiBase';
import type { DataSource } from './cockpitTypes';
import type { HardwareLinks } from '@/store';

interface SettingsViewProps {
  source: DataSource;
  canSwitchSource: boolean;
  onChangeSource: (src: DataSource) => void;
  links: HardwareLinks;
  onOpenConnectModal: () => void;
}

interface SystemStatusInfo {
  hardware_connected: boolean;
  simulation_running: boolean;
  sim_available: boolean;
}

interface CameraStatusInfo {
  stream_url: string;
  camera_status: string;
  model_name: string;
  model_status: string;
}

export const SettingsView = memo(function SettingsView({
  source,
  canSwitchSource,
  onChangeSource,
  links,
  onOpenConnectModal,
}: SettingsViewProps) {
  const [sys, setSys] = useState<SystemStatusInfo | null>(null);
  const [camUrl, setCamUrl] = useState('rtsp://192.168.1.100:8554/live');
  const [camInfo, setCamInfo] = useState<CameraStatusInfo | null>(null);
  const [hwDef, setHwDef] = useState<{ drone_name?: string; host?: string; ros_port?: number } | null>(null);
  const [savingCam, setSavingCam] = useState(false);
  const [saveMsg, setSaveMsg] = useState('');

  const loadInfo = async () => {
    try {
      const [sRes, cRes, dRes] = await Promise.all([
        fetch(`${API_BASE}/api/system/status`),
        fetch(`${API_BASE}/api/camera/status`),
        fetch(`${API_BASE}/api/hardware/defaults`),
      ]);
      if (sRes.ok) setSys(await sRes.json());
      if (cRes.ok) {
        const c = await cRes.json();
        setCamInfo(c);
        if (c.stream_url) setCamUrl(c.stream_url);
      }
      if (dRes.ok) setHwDef(await dRes.json());
    } catch {
      /* offline */
    }
  };

  useEffect(() => {
    void loadInfo();
  }, []);

  const saveCameraUrl = async (e: React.FormEvent) => {
    e.preventDefault();
    setSavingCam(true);
    setSaveMsg('');
    try {
      const res = await fetch(`${API_BASE}/api/camera/config`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ stream_url: camUrl }),
      });
      if (res.ok) {
        const d = await res.json();
        setCamInfo(d);
        setSaveMsg('Stream endpoint updated.');
      }
    } catch {
      setSaveMsg('Failed to update backend config.');
    } finally {
      setSavingCam(false);
    }
  };

  const desktopInfo = (window as Window & { nidarDesktop?: { isDesktop?: boolean; platform?: string } }).nidarDesktop;

  return (
    <div className="flex-1 overflow-y-auto p-6" style={{ background: '#F4F6F8' }}>
      <div className="max-w-4xl mx-auto grid grid-cols-1 md:grid-cols-2 gap-4 font-mono">
        {/* Operating Profile Card */}
        <section className="glass-panel rounded-xl p-4 space-y-3">
          <div className="flex items-center gap-2 text-xs font-bold uppercase tracking-wider text-[#0F172A]">
            <Server size={14} color="#0D9488" />
            Operating Environment Source
          </div>
          <p className="text-[11px] text-muted leading-relaxed">
            Switch between Gazebo/PX4 SITL simulation and physical Jetson/MAVLink drone hardware (locked while airborne).
          </p>
          <div className="grid grid-cols-2 gap-2">
            <button
              type="button"
              disabled={!canSwitchSource}
              onClick={() => onChangeSource('simulation')}
              className="py-2 rounded-lg border text-[11px] font-bold uppercase transition-colors disabled:opacity-45"
              style={
                source === 'simulation'
                  ? { borderColor: '#0D9488', background: 'rgba(13,148,136,0.10)', color: '#0D9488' }
                  : { borderColor: '#E2E8F0', background: '#F8FAFC', color: '#475569' }
              }
            >
              Simulation (SITL)
            </button>
            <button
              type="button"
              disabled={!canSwitchSource}
              onClick={() => onChangeSource('hardware')}
              className="py-2 rounded-lg border text-[11px] font-bold uppercase transition-colors disabled:opacity-45"
              style={
                source === 'hardware'
                  ? { borderColor: '#D97706', background: 'rgba(217,119,6,0.10)', color: '#B45309' }
                  : { borderColor: '#E2E8F0', background: '#F8FAFC', color: '#475569' }
              }
            >
              Real Hardware
            </button>
          </div>
          <div className="pt-2 border-t text-[10px] space-y-1 text-muted" style={{ borderColor: '#E2E8F0' }}>
            <div className="flex justify-between">
              <span>ROS / Gazebo Runtime Available:</span>
              <span className="font-semibold" style={{ color: sys?.sim_available ? '#059669' : '#B45309' }}>
                {sys?.sim_available ? 'YES' : 'HOST REQUIRES DOCKER / UBUNTU'}
              </span>
            </div>
            <div className="flex justify-between">
              <span>API Base:</span>
              <span className="text-[#0F172A] font-medium">{API_BASE || window.location.origin}</span>
            </div>
            <div className="flex justify-between">
              <span>Desktop Runtime:</span>
              <span className="text-[#0D9488] font-semibold">
                {desktopInfo?.isDesktop ? `Electron (${desktopInfo.platform})` : 'Browser'}
              </span>
            </div>
          </div>
        </section>

        {/* Drone Links Card */}
        <section className="glass-panel rounded-xl p-4 space-y-3">
          <div className="flex items-center gap-2 text-xs font-bold uppercase tracking-wider text-[#0F172A]">
            <Radio size={14} color="#D97706" />
            Vehicle &amp; Radio Connection Manager
          </div>
          <div className="space-y-1.5 text-[11px]">
            <div className="flex justify-between"><span className="text-muted">Default Vehicle:</span><span className="text-[#0F172A] font-semibold">{hwDef?.drone_name ?? 'OFFGRID-01'}</span></div>
            <div className="flex justify-between"><span className="text-muted">Default Jetson ROS URI:</span><span className="text-[#0F172A] font-semibold">{hwDef?.host ?? '10.42.0.50'}:{hwDef?.ros_port ?? 11311}</span></div>
            <div className="flex justify-between"><span className="text-muted">Wi-Fi (ROS) Status:</span><span className="font-semibold" style={{ color: links.ros === 'CONNECTED' ? '#059669' : '#475569' }}>{links.ros}</span></div>
            <div className="flex justify-between"><span className="text-muted">Radio (MAVLink) Status:</span><span className="font-semibold" style={{ color: links.radio === 'CONNECTED' ? '#059669' : '#475569' }}>{links.radio}</span></div>
          </div>
          <button
            type="button"
            onClick={onOpenConnectModal}
            className="w-full py-2 rounded-lg border text-[11px] font-bold uppercase flex items-center justify-center gap-2 transition-colors hover:bg-[#EEF2F6]"
            style={{ borderColor: '#0D9488', background: 'rgba(13,148,136,0.10)', color: '#0D9488' }}
          >
            <Wifi size={13} /> Open Wi-Fi / SiK Radio / UDP Config
          </button>
        </section>

        {/* FC Camera & ONNX Vision Card */}
        <section className="glass-panel rounded-xl p-4 space-y-3 md:col-span-2">
          <div className="flex items-center justify-between">
            <div className="flex items-center gap-2 text-xs font-bold uppercase tracking-wider text-[#0F172A]">
              <Camera size={14} color="#0D9488" />
              Camera Ingestion &amp; ONNX Vision Inference
            </div>
            <button type="button" onClick={() => void loadInfo()} className="text-[10px] text-muted hover:text-text flex items-center gap-1">
              <RefreshCw size={11} /> Refresh
            </button>
          </div>
          <form onSubmit={saveCameraUrl} className="flex flex-col sm:flex-row gap-2">
            <input
              type="text"
              value={camUrl}
              onChange={(e) => setCamUrl(e.target.value)}
              className="flex-1 px-3 py-2 rounded-lg bg-[#F8FAFC] border border-[#CBD5E1] text-xs text-[#0F172A] outline-none focus:border-[#0D9488]"
              placeholder="rtsp://192.168.1.100:8554/live"
            />
            <button
              type="submit"
              disabled={savingCam}
              className="px-4 py-2 rounded-lg text-xs font-bold uppercase text-white"
              style={{ background: '#0D9488' }}
            >
              {savingCam ? 'Saving...' : 'Update Stream URL'}
            </button>
          </form>
          <div className="flex flex-wrap items-center justify-between gap-2 text-[10px] text-muted pt-1">
            <span className="flex items-center gap-1.5">
              <Cpu size={12} color="#0D9488" />
              Model: <strong className="text-[#0F172A]">{camInfo?.model_name ?? 'YOLO26s-Person'}</strong> · {camInfo?.model_status ?? 'READY'}
            </span>
            {saveMsg && <span className="font-semibold text-[#059669]">{saveMsg}</span>}
          </div>
        </section>
      </div>
    </div>
  );
});

import React, { useState, useEffect, useCallback } from 'react';
import { X, Wifi, Cpu, AlertTriangle, Loader2, Info, Radio, Network, RotateCw, PowerOff } from 'lucide-react';
import {
  useHardwareStore, type DroneConnectionConfig, type LinkStatus, type RadioConnectionConfig,
} from '@/store';
import { API_BASE } from '@/services/apiBase';

interface ConnectDroneModalProps {
  isOpen: boolean;
  onClose: () => void;
}

interface DetectedPort {
  port: string;
  description: string;
}

type Tab = 'wifi' | 'radio' | 'ip';

const BAUDS = ['57600', '115200', '230400', '460800', '921600'];

/**
 * CONNECT: the GCS reaches the drone over two independent links, either or both.
 *   Wi-Fi (ROS)       the onboard stack on the Jetson: map, camera, survivors, checks, commands.
 *   Telemetry radio   MAVLink straight to PX4 on TELEM1 (or UDP / TCP for IP radios): telemetry,
 *                     mission phase, readiness, survivors and the commands; no map or camera.
 * Defaults come from nidar_config/config/hardware.yaml.
 */
interface TabButtonProps {
  active: boolean;
  icon: React.ReactNode;
  label: string;
  onClick: () => void;
}

function TabButton({ active, icon, label, onClick }: TabButtonProps) {
  return (
    <button
      type="button"
      onClick={onClick}
      className={`flex-1 flex items-center justify-center gap-1.5 px-2.5 py-2 rounded-md text-[10px] tracking-wider border transition-all font-semibold ${
        active
          ? 'border-[#0D9488] bg-[#0D9488]/10 text-[#0D9488]'
          : 'border-[#E2E8F0] bg-[#F8FAFC] text-[#475569] hover:border-[#CBD5E1]'
      }`}
    >
      {icon}
      <span className="truncate">{label}</span>
    </button>
  );
}

export function ConnectDroneModal({ isOpen, onClose }: ConnectDroneModalProps) {
  const links = useHardwareStore(s => s.links);
  const linkError = useHardwareStore(s => s.linkError);
  const connectDrone = useHardwareStore(s => s.connectDrone);
  const connectRadio = useHardwareStore(s => s.connectRadio);
  const disconnectRadio = useHardwareStore(s => s.disconnectRadio);
  const disconnectWifi = useHardwareStore(s => s.disconnectWifi);

  const [tab, setTab] = useState<Tab>('wifi');
  const [droneName, setDroneName] = useState('NIDAR-01');
  const [host, setHost] = useState('10.42.0.50');
  const [rosPort, setRosPort] = useState('11311');
  const [gcsIp, setGcsIp] = useState('');

  const [ports, setPorts] = useState<DetectedPort[]>([]);
  const [scanning, setScanning] = useState(false);
  const [serialPort, setSerialPort] = useState('');
  const [baud, setBaud] = useState('57600');
  const [qgcMirror, setQgcMirror] = useState(true);

  const [ipProto, setIpProto] = useState<'udpin' | 'udpout' | 'tcp'>('udpin');
  const [ipHost, setIpHost] = useState('0.0.0.0');
  const [ipPort, setIpPort] = useState('14560');

  const [isSubmitting, setIsSubmitting] = useState(false);

  const scanPorts = useCallback(async () => {
    setScanning(true);
    try {
      const r = await fetch(`${API_BASE}/api/hardware/radio/ports`);
      const d = r.ok ? await r.json() : null;
      if (d && Array.isArray(d.ports)) {
        setPorts(d.ports);
        // A SiK radio's USB adapter (FTDI / CP210x / CH340) shows as ttyUSB / COMn.
        setSerialPort(cur => cur || (d.ports.find((p: DetectedPort) => /USB|COM/i.test(p.port))?.port
                                     ?? d.ports[0]?.port ?? ''));
      }
    } catch {
      // backend offline: type the port instead
    } finally {
      setScanning(false);
    }
  }, []);

  useEffect(() => {
    if (!isOpen) return;
    fetch(`${API_BASE}/api/hardware/defaults`)
      .then(r => (r.ok ? r.json() : null))
      .then(d => {
        if (!d) return;
        if (d.drone_name) setDroneName(d.drone_name);
        if (d.host) setHost(d.host);
        if (d.ros_port) setRosPort(String(d.ros_port));
      })
      .catch(() => { /* backend offline: keep the built-in defaults */ });
    scanPorts();
  }, [isOpen, scanPorts]);

  const handleConnect = async (e: React.FormEvent) => {
    e.preventDefault();
    setIsSubmitting(true);
    let ok: boolean;
    if (tab === 'wifi') {
      const config: DroneConnectionConfig = {
        drone_name: droneName.trim() || 'NIDAR-01',
        host: host.trim(),
        ros_port: parseInt(rosPort, 10) || 11311,
        gcs_ip: gcsIp.trim() || undefined,
      };
      ok = await connectDrone(config);
    } else {
      const config: RadioConnectionConfig = tab === 'radio'
        ? { device: serialPort.trim(), baud: parseInt(baud, 10) || 57600, qgc_mirror: qgcMirror }
        : { device: `${ipProto}:${ipHost.trim()}:${parseInt(ipPort, 10) || 14560}` };
      ok = await connectRadio(config);
    }
    setIsSubmitting(false);
    if (ok) onClose();
  };

  if (!isOpen) return null;

  const inputCls = 'w-full rounded-md bg-[#F8FAFC] border border-[#CBD5E1] focus:border-[#0D9488] px-3 py-2 text-xs font-mono text-[#0F172A] outline-none';
  const labelCls = 'block text-[9px] font-bold text-[#64748B] uppercase tracking-widest mb-1';
  const busy = isSubmitting || links.ros === 'CONNECTING' || links.radio === 'CONNECTING';
  const tabError = linkError && ((tab === 'wifi') === (linkError.link === 'ros')) ? linkError.message : null;

  const statusColor = (s: LinkStatus) =>
    s === 'CONNECTED' ? '#059669' : s === 'DEGRADED' ? '#D97706' : s === 'CONNECTING' ? '#0D9488' : '#64748B';

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center p-4 bg-slate-900/35 backdrop-blur-sm">
      <div
        className="w-full max-w-xl rounded-xl bg-white border border-[#E2E8F0] text-[#0F172A] font-mono shadow-xl flex flex-col max-h-[92vh] overflow-hidden"
      >
        {/* Header */}
        <div className="flex items-start justify-between p-5 border-b border-[#E2E8F0] bg-[#F8FAFC]">
          <div>
            <div className="flex items-center gap-2.5">
              <span className="w-2.5 h-2.5 rounded-full bg-[#0D9488]" />
              <h2 className="text-base font-black tracking-[0.16em] text-[#0F172A] uppercase">
                OFFGRID GCS · CONNECT VEHICLE
              </h2>
            </div>
            <p className="text-[11px] text-[#64748B] mt-1 tracking-wide">
              Wi-Fi ROS for full telemetry/map; Telemetry radio as independent MAVLink link
            </p>
          </div>
          <button
            onClick={onClose}
            className="text-[#64748B] hover:text-[#0F172A] p-1 rounded hover:bg-[#E2E8F0] transition-colors"
            title="Close"
          >
            <X size={18} />
          </button>
        </div>

        <form onSubmit={handleConnect} className="flex-1 overflow-y-auto p-5 space-y-5">
          {/* Both links, as they stand */}
          <div className="rounded-lg border border-[#E2E8F0] bg-[#F8FAFC] divide-y divide-[#E2E8F0] text-[10px]">
            {([
              ['ros', 'WI-FI (ROS)', links.ros, null],
              ['radio', 'RADIO (MAVLINK)', links.radio, links.radioDevice],
            ] as [string, string, LinkStatus, string | null][]).map(([key, name, st, detail]) => (
              <div key={key} className="flex items-center gap-2 px-3 py-2">
                <span className="w-2 h-2 rounded-full shrink-0" style={{ background: statusColor(st) }} />
                <span className="font-bold tracking-wider text-[#0F172A] w-32">{name}</span>
                <span className="font-semibold" style={{ color: statusColor(st) }}>{st}</span>
                {detail && st !== 'DISCONNECTED' && <span className="text-[#64748B] truncate">{detail}</span>}
                {key === 'radio' && links.rssi && st === 'CONNECTED' && (
                  <span className="text-[#64748B]">RSSI {links.rssi.rssi}/{links.rssi.remrssi}</span>
                )}
                {st !== 'DISCONNECTED' && (
                  <button
                    type="button"
                    onClick={() => { void (key === 'radio' ? disconnectRadio() : disconnectWifi()); }}
                    className="ml-auto flex items-center gap-1 text-[#64748B] hover:text-[#DC2626]"
                    title={key === 'radio' ? 'Close the radio link' : 'Close the Wi-Fi link'}
                  >
                    <PowerOff size={10} /> CLOSE
                  </button>
                )}
              </div>
            ))}
          </div>

          <div className="flex gap-2">
            <TabButton active={tab === 'wifi'} onClick={() => setTab('wifi')}
              icon={<Wifi size={11} className="shrink-0" />} label="WI-FI (ROS)" />
            <TabButton active={tab === 'radio'} onClick={() => setTab('radio')}
              icon={<Radio size={11} className="shrink-0" />} label="TELEMETRY RADIO" />
            <TabButton active={tab === 'ip'} onClick={() => setTab('ip')}
              icon={<Network size={11} className="shrink-0" />} label="UDP / TCP" />
          </div>

          {tab === 'wifi' && (
            <div className="grid grid-cols-12 gap-2.5">
              <div className="col-span-12">
                <label className={labelCls}>DRONE NAME</label>
                <input value={droneName} onChange={e => setDroneName(e.target.value)} className={inputCls} />
              </div>
              <div className="col-span-8">
                <label className={labelCls}>JETSON IP (WI-FI)</label>
                <input value={host} onChange={e => setHost(e.target.value)} className={inputCls}
                  placeholder="10.42.0.50" required />
              </div>
              <div className="col-span-4">
                <label className={labelCls}>ROS MASTER PORT</label>
                <input value={rosPort} onChange={e => setRosPort(e.target.value)} className={inputCls}
                  inputMode="numeric" />
              </div>
              <div className="col-span-12">
                <label className={labelCls}>THIS GCS&apos;S IP (BLANK = AUTOMATIC)</label>
                <input value={gcsIp} onChange={e => setGcsIp(e.target.value)} className={inputCls}
                  placeholder="the address on the interface that reaches the Jetson" />
              </div>
            </div>
          )}

          {tab === 'radio' && (
            <div className="grid grid-cols-12 gap-2.5">
              <div className="col-span-8">
                <label className={labelCls}>RADIO PORT ON THIS LAPTOP</label>
                <div className="flex gap-1.5">
                  <select value={serialPort} onChange={e => setSerialPort(e.target.value)} className={inputCls}>
                    {ports.length === 0 && <option value="">no serial port found</option>}
                    {ports.map(p => (
                      <option key={p.port} value={p.port}>{p.port} — {p.description}</option>
                    ))}
                  </select>
                  <button type="button" onClick={scanPorts} title="Scan again"
                    className="px-2 border border-zinc-700 text-zinc-400 hover:text-white">
                    <RotateCw size={12} className={scanning ? 'animate-spin' : ''} />
                  </button>
                </div>
              </div>
              <div className="col-span-4">
                <label className={labelCls}>BAUD</label>
                <select value={baud} onChange={e => setBaud(e.target.value)} className={inputCls}>
                  {BAUDS.map(b => <option key={b} value={b}>{b}</option>)}
                </select>
              </div>
              <label className="col-span-12 flex items-center gap-2 text-[10px] text-[#475569]">
                <input type="checkbox" checked={qgcMirror} onChange={e => setQgcMirror(e.target.checked)} />
                Share with external GCS (receives mirrored traffic on UDP 14550)
              </label>
            </div>
          )}

          {tab === 'ip' && (
            <div className="grid grid-cols-12 gap-2.5">
              <div className="col-span-4">
                <label className={labelCls}>PROTOCOL</label>
                <select value={ipProto} onChange={e => {
                  const v = e.target.value as typeof ipProto;
                  setIpProto(v);
                  if (v === 'udpin') { setIpHost('0.0.0.0'); setIpPort('14560'); }
                  if (v === 'tcp') { setIpPort('5760'); }
                }} className={inputCls}>
                  <option value="udpin">UDP — listen</option>
                  <option value="udpout">UDP — send to</option>
                  <option value="tcp">TCP — connect to</option>
                </select>
              </div>
              <div className="col-span-5">
                <label className={labelCls}>{ipProto === 'udpin' ? 'LISTEN ON' : 'HOST'}</label>
                <input value={ipHost} onChange={e => setIpHost(e.target.value)} className={inputCls} required />
              </div>
              <div className="col-span-3">
                <label className={labelCls}>PORT</label>
                <input value={ipPort} onChange={e => setIpPort(e.target.value)} className={inputCls}
                  inputMode="numeric" required />
              </div>
            </div>
          )}

          <div className="p-3 rounded-lg border border-[#E2E8F0] bg-[#F8FAFC] text-[10px] text-[#475569] leading-relaxed space-y-1.5">
            <div className="flex items-center gap-1.5 text-[#0F172A] font-bold tracking-wider uppercase">
              <Info size={11} className="text-[#0D9488]" /> {tab === 'wifi' ? 'Wi-Fi link' : 'MAVLink link'}
            </div>
            {tab === 'wifi' ? (
              <>
                <div className="flex gap-1.5">
                  <Cpu size={11} className="shrink-0 mt-0.5 text-[#0D9488]" />
                  <span>
                    Onboard stack up on Jetson: <span className="text-[#0F172A] font-semibold">scripts/jetson_onboard.sh bringup</span>
                    {' '}(prints READY). GCS connects over vehicle Wi-Fi.
                  </span>
                </div>
                <div className="flex gap-1.5">
                  <Wifi size={11} className="shrink-0 mt-0.5 text-[#0D9488]" />
                  <span>
                    Map, camera (onboard JPEG, only while shown), survivors, pre-flight checks and commands.
                  </span>
                </div>
              </>
            ) : (
              <>
                <div className="flex gap-1.5">
                  <Radio size={11} className="shrink-0 mt-0.5 text-[#D97706]" />
                  <span>
                    {tab === 'radio'
                      ? 'The air radio sits on TELEM1 (hardware.yaml fcu.telem1_baud). Select ground USB serial port & baud.'
                      : 'For IP radios (SIYI / T12 data links) and MAVLink routers.'}
                  </span>
                </div>
                <div className="flex gap-1.5">
                  <Network size={11} className="shrink-0 mt-0.5 text-[#0D9488]" />
                  <span>
                    PX4 mode, attitude, position, battery; readiness and survivors. LAND works directly via PX4; TAKEOFF/ABORT need <span className="text-[#0F172A] font-semibold">commander.mavlink_commands: true</span>.
                  </span>
                </div>
              </>
            )}
            <div className="text-[#64748B]">
              Closing a link cleanly keeps the drone&apos;s onboard flight controller running.
            </div>
          </div>

          {tabError && (
            <div className="p-3 rounded-lg border border-[#DC2626]/40 bg-red/10 text-[#B91C1C] text-[10px]">
              <div className="flex items-start gap-2">
                <AlertTriangle size={15} className="shrink-0 text-[#DC2626]" />
                <span className="font-bold break-words">{tabError}</span>
              </div>
            </div>
          )}

          {/* Action Buttons */}
          <div className="flex items-center gap-3 pt-2">
            <button
              type="button"
              onClick={onClose}
              className="flex-1 py-2.5 rounded-lg border border-[#CBD5E1] bg-[#F8FAFC] hover:bg-[#EEF2F6] text-xs font-mono font-bold tracking-[0.12em] text-[#475569] uppercase transition-all"
            >
              CLOSE
            </button>

            <button
              type="submit"
              disabled={busy || (tab === 'radio' && !serialPort)}
              className="flex-[2] flex items-center justify-center gap-2 py-2.5 rounded-lg text-xs font-mono font-bold tracking-[0.16em] uppercase transition-all text-white disabled:opacity-50"
              style={{ background: '#0D9488' }}
            >
              {busy ? (
                <>
                  <Loader2 size={15} className="animate-spin" />
                  CONNECTING...
                </>
              ) : (
                <>
                  {tab === 'wifi' ? <Wifi size={15} /> : <Radio size={15} />}
                  {tab === 'wifi' ? 'CONNECT WI-FI' : 'OPEN MAVLINK LINK'}
                </>
              )}
            </button>
          </div>
        </form>
      </div>
    </div>
  );
}

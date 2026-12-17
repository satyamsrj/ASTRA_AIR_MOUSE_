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
      className={`flex-1 flex items-center justify-center gap-1.5 px-2.5 py-2 text-[10px] tracking-wider border transition-all ${
        active
          ? 'border-[#FFB000] bg-[#FFB000]/15 text-[#FFB000] shadow-[0_0_10px_rgba(255,176,0,0.2)]'
          : 'border-zinc-800 bg-[#1A1B20] text-zinc-300 hover:border-zinc-600'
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

  const inputCls = 'w-full bg-[#1A1B20] border border-zinc-700 focus:border-[#FFB000] px-3 py-2 text-xs font-mono text-white outline-none';
  const labelCls = 'block text-[9px] font-bold text-zinc-400 uppercase tracking-widest mb-1';
  const busy = isSubmitting || links.ros === 'CONNECTING' || links.radio === 'CONNECTING';
  const tabError = linkError && ((tab === 'wifi') === (linkError.link === 'ros')) ? linkError.message : null;

  const statusColor = (s: LinkStatus) =>
    s === 'CONNECTED' ? '#00FF41' : s === 'DEGRADED' ? '#FF5500' : s === 'CONNECTING' ? '#FFB000' : '#52525B';

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center p-4 bg-black/80 backdrop-blur-sm animate-in fade-in duration-200">
      <div
        className="w-full max-w-xl bg-[#131418] border border-[#FFB000] text-[#E4E4E7] font-mono shadow-[0_0_40px_rgba(255,176,0,0.2)] flex flex-col max-h-[92vh] overflow-hidden"
        style={{ borderColor: '#FFB000' }}
      >
        {/* Header */}
        <div className="flex items-start justify-between p-5 border-b border-zinc-800 bg-[#18191E]">
          <div>
            <div className="flex items-center gap-2.5">
              <span className="w-2.5 h-2.5 rounded-full bg-[#FFB000] animate-pulse" />
              <h2 className="text-base font-black tracking-[0.2em] text-white uppercase">
                CONNECT DRONE
              </h2>
            </div>
            <p className="text-[11px] text-zinc-400 mt-1 tracking-wider">
              Wi-Fi for everything; the telemetry radio as a second, independent link
            </p>
          </div>
          <button
            onClick={onClose}
            className="text-zinc-400 hover:text-white p-1 hover:bg-zinc-800 transition-colors"
            title="Close"
          >
            <X size={18} />
          </button>
        </div>

        <form onSubmit={handleConnect} className="flex-1 overflow-y-auto p-5 space-y-5">
          {/* Both links, as they stand */}
          <div className="border border-zinc-800 bg-[#16171C] divide-y divide-zinc-800 text-[10px]">
            {([
              ['ros', 'WI-FI (ROS)', links.ros, null],
              ['radio', 'RADIO (MAVLINK)', links.radio, links.radioDevice],
            ] as [string, string, LinkStatus, string | null][]).map(([key, name, st, detail]) => (
              <div key={key} className="flex items-center gap-2 px-3 py-2">
                <span className="w-2 h-2 rounded-full shrink-0" style={{ background: statusColor(st) }} />
                <span className="font-bold tracking-wider text-zinc-300 w-32">{name}</span>
                <span style={{ color: statusColor(st) }}>{st}</span>
                {detail && st !== 'DISCONNECTED' && <span className="text-zinc-500 truncate">{detail}</span>}
                {key === 'radio' && links.rssi && st === 'CONNECTED' && (
                  <span className="text-zinc-500">RSSI {links.rssi.rssi}/{links.rssi.remrssi}</span>
                )}
                {st !== 'DISCONNECTED' && (
                  <button
                    type="button"
                    onClick={() => { void (key === 'radio' ? disconnectRadio() : disconnectWifi()); }}
                    className="ml-auto flex items-center gap-1 text-zinc-500 hover:text-red-400"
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
              <label className="col-span-12 flex items-center gap-2 text-[10px] text-zinc-300">
                <input type="checkbox" checked={qgcMirror} onChange={e => setQgcMirror(e.target.checked)} />
                Share with QGroundControl (it receives the radio on UDP 14550)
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

          <div className="p-3 border border-zinc-800 bg-[#16171C] text-[10px] text-zinc-400 leading-relaxed space-y-1.5">
            <div className="flex items-center gap-1.5 text-zinc-300 font-bold tracking-wider uppercase">
              <Info size={11} className="text-[#00F0FF]" /> {tab === 'wifi' ? 'Wi-Fi link' : 'MAVLink link'}
            </div>
            {tab === 'wifi' ? (
              <>
                <div className="flex gap-1.5">
                  <Cpu size={11} className="shrink-0 mt-0.5 text-[#FFB000]" />
                  <span>
                    Onboard stack up on the Jetson: <span className="text-amber-300">scripts/jetson_onboard.sh bringup</span>
                    {' '}(it prints READY). This GCS is on the drone&apos;s Wi-Fi.
                  </span>
                </div>
                <div className="flex gap-1.5">
                  <Wifi size={11} className="shrink-0 mt-0.5 text-[#FFB000]" />
                  <span>
                    Map, camera (onboard JPEG, only while shown), survivors, the 14 pre-flight checks and the
                    commands. Point clouds and raw images stay on the drone.
                  </span>
                </div>
              </>
            ) : (
              <>
                <div className="flex gap-1.5">
                  <Radio size={11} className="shrink-0 mt-0.5 text-[#FFB000]" />
                  <span>
                    {tab === 'radio'
                      ? 'The air radio sits on the flight controller’s TELEM1 (PX4 MAV_0_CONFIG; hardware.yaml fcu.telem1_baud). The baud here is the ground radio’s USB serial speed.'
                      : 'For IP radios (SIYI / T12 data links) and MAVLink routers. QGroundControl owns UDP 14550: listen on another port.'}
                  </span>
                </div>
                <div className="flex gap-1.5">
                  <Network size={11} className="shrink-0 mt-0.5 text-[#FFB000]" />
                  <span>
                    PX4 mode, attitude, position, battery; mission phase, readiness and survivors from the
                    onboard commander&apos;s messages. No map or camera. LAND is PX4&apos;s own and works without
                    the Wi-Fi or the Jetson; TAKEOFF and ABORT need <span className="text-amber-300">commander.mavlink_commands: true</span>.
                  </span>
                </div>
              </>
            )}
            <div className="text-zinc-500">
              Use both: commands go over the Wi-Fi and fall back to the radio. Closing a link never stops the drone.
            </div>
          </div>

          {tabError && (
            <div className="p-3 border border-red-600/80 bg-red-950/50 text-red-300 text-[10px]">
              <div className="flex items-start gap-2">
                <AlertTriangle size={15} className="shrink-0 text-red-400" />
                <span className="font-bold break-words">{tabError}</span>
              </div>
            </div>
          )}

          {/* Action Buttons */}
          <div className="flex items-center gap-3 pt-2">
            <button
              type="button"
              onClick={onClose}
              className="flex-1 py-3 border border-zinc-700 bg-zinc-800/60 hover:bg-zinc-700 text-xs font-mono font-bold tracking-[0.15em] text-zinc-300 uppercase transition-all"
            >
              CLOSE
            </button>

            <button
              type="submit"
              disabled={busy || (tab === 'radio' && !serialPort)}
              className="flex-[2] flex items-center justify-center gap-2 py-3 text-xs font-mono font-bold tracking-[0.2em] uppercase transition-all text-black disabled:opacity-50"
              style={{
                background: 'linear-gradient(135deg, #FFB000 0%, #FF8C00 100%)',
                boxShadow: '0 0 20px rgba(255,176,0,0.3)',
              }}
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

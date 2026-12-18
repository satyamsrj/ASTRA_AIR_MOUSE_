import { useEffect } from 'react';
import {
  useHardwareStore, type ArenaInfo, type HardwareLinks, type LinkStatus, type OnboardStatus,
} from '@/store';
import { ManagedWebSocket } from '@/services/websocket';
import { API_BASE, WS_BASE } from '@/services/apiBase';
import { decodeBinaryMap, decodeMap, type MapPayload } from '@/hooks/useSimulationBackend';
import type {
  AutonomyInfo, DroneState, MissionEvent, MissionPhase, MissionState, Survivor, SystemHealth,
  WallClearance,
} from '@/types';

interface HardwarePayload {
  drone: DroneState;
  mission_state: MissionState;
  mission_timer: number;
  mission_phases?: MissionPhase[];
  health: SystemHealth;
  autonomy?: AutonomyInfo;
  survivors?: Survivor[];
  clearance?: WallClearance | null;
  link: {
    status: LinkStatus;
    config: { drone_name: string; host: string };
    ros: { status: LinkStatus };
    radio: { status: LinkStatus; config: { device?: string }; rssi: HardwareLinks['rssi'] };
  };
  onboard: OnboardStatus | null;
  armed: boolean;
  aborted: boolean;
}

interface WsEnvelope<T> {
  type: string;
  payload: T;
}

const STALE_MS = 3000;          // no telemetry for this long = GCS backend unreachable
const TRAJ_MIN_STEP_M = 0.05;

/**
 * useHardwareBackend — drives the Hardware Dashboard from the GCS backend's link to the real
 * drone (HardwareService: the onboard stack on the Jetson over the ROS link). The same shapes as
 * the simulation (useSimulationBackend), plus the link state and the onboard commander's
 * pre-flight checks.
 */
export function useHardwareBackend() {
  useEffect(() => {
    const hw = useHardwareStore.getState;
    const seenEvents = new Set<string>(hw().events.map(e => `${e.id}@${e.timestamp}`));
    let lastTelemetry = 0;
    let lastLink: LinkStatus | null = null;
    let lastArmed = false;
    let backendDownReported = false;

    fetch(`${API_BASE}/api/simulation/arena`)
      .then(r => (r.ok ? r.json() : null))
      .then((a: ArenaInfo | null) => { if (a) hw().setArena(a); })
      .catch(() => { /* backend offline: the map draws without the grid */ });

    const telemetry = new ManagedWebSocket(`${WS_BASE}/hardware`, 'Hardware');
    const events = new ManagedWebSocket(`${WS_BASE}/hardware/events`, 'HardwareEvents');
    const mapWs = new ManagedWebSocket(`${WS_BASE}/hardware/map?format=binary`, 'HardwareMap');

    const unsubTelemetry = telemetry.subscribe((raw) => {
      const msg = raw as WsEnvelope<HardwarePayload>;
      if (msg.type !== 'telemetry' || !msg.payload) return;
      const p = msg.payload;
      const s = hw();
      lastTelemetry = Date.now();
      backendDownReported = false;

      // The backend owns the links; the store only mirrors them (CONNECTING is shown while the
      // operator's own CONNECT request is in flight).
      const links = s.links;
      const radioDevice = p.link.radio.config?.device ?? null;
      if (links.ros !== p.link.ros.status || links.radio !== p.link.radio.status
          || links.radioDevice !== radioDevice || links.rssi?.rssi !== p.link.radio.rssi?.rssi) {
        if (!(links.ros === 'CONNECTING' && p.link.ros.status === 'DISCONNECTED')
            && !(links.radio === 'CONNECTING' && p.link.radio.status === 'DISCONNECTED')) {
          s.setLinks({ ros: p.link.ros.status, radio: p.link.radio.status, radioDevice,
                       rssi: p.link.radio.rssi });
        }
      }
      const link = p.link.status;
      if (link !== lastLink) {
        if ((link === 'CONNECTED' || link === 'DEGRADED') && s.hwConnectionState !== link) {
          s.setConnectionState(link, link === 'DEGRADED' ? 'No data from the drone for > 3 s' : null);
        } else if (link === 'DISCONNECTED' && s.hwConnectionState !== 'ERROR'
                   && s.hwConnectionState !== 'CONNECTING') {
          s.setConnectionState('DISCONNECTED', null);
        }
        if (link === 'CONNECTED' && lastLink !== 'DEGRADED') s.clearTrajectory();
        lastLink = link;
      }
      if (link === 'DISCONNECTED') { s.setClearance(null); return; }

      s.setDrone({ ...p.drone, connectionStatus: link === 'CONNECTED' ? 'CONNECTED' : 'DEGRADED' });
      s.setMissionState(p.mission_state);
      s.setMissionTimer(p.mission_timer);
      if (p.health) s.setHealth(p.health);
      if (p.autonomy) s.setAutonomy(p.autonomy);
      if (p.survivors) s.setSurvivors(p.survivors);
      if (p.mission_phases) s.setMissionPhases(p.mission_phases);
      s.setOnboard(p.onboard);
      s.setClearance(p.clearance);
      // a new flight (disarmed -> armed) starts a new closest-approach record
      if (p.armed && !lastArmed) s.resetClearanceMin();
      lastArmed = !!p.armed;
      s.setArmed(p.armed);
      s.setEmergencyAborted(p.aborted);

      const { x, y } = p.drone.position;
      if (x !== null && y !== null) {
        const traj = hw().trajectory;
        const last = traj[traj.length - 1];
        if (!last || Math.hypot(x - last.x, y - last.y) >= TRAJ_MIN_STEP_M) {
          s.addTrajectoryPoint({ x, y, timestamp: Date.now() });
        }
      }
    });

    const unsubEvents = events.subscribe((raw) => {
      const msg = raw as WsEnvelope<MissionEvent>;
      if (msg.type !== 'event' || !msg.payload) return;
      const key = `${msg.payload.id}@${msg.payload.timestamp}`;
      if (seenEvents.has(key)) return;
      seenEvents.add(key);
      hw().addEvent(msg.payload);
    });

    const unsubMap = mapWs.subscribe((raw) => {
      if (raw instanceof ArrayBuffer) {
        const decoded = decodeBinaryMap(raw);
        if (decoded) hw().setMap(decoded);
        return;
      }
      const msg = raw as WsEnvelope<MapPayload | null>;
      if (msg.type !== 'map') return;
      const data = msg.payload ? decodeMap(msg.payload) : null;
      hw().setMap(msg.payload && msg.payload.meta && data
        ? { meta: msg.payload.meta, data, timestamp: msg.payload.timestamp }
        : null);
    });

    telemetry.connect();
    events.connect();
    mapWs.connect();

    const watchdog = setInterval(() => {
      if (Date.now() - lastTelemetry < STALE_MS || backendDownReported) return;
      backendDownReported = true;
      const s = hw();
      if (s.hwConnectionState === 'CONNECTED') s.setConnectionState('DEGRADED', 'GCS backend unreachable');
      s.addEvent({
        id: `ui-${Date.now()}`, timestamp: Date.now(), level: 'ERROR',
        message: 'GCS BACKEND UNREACHABLE — start it with catkin_ws/src/nidar_gcs/scripts/start_gcs.sh',
      });
    }, 1000);

    return () => {
      clearInterval(watchdog);
      unsubTelemetry();
      unsubEvents();
      unsubMap();
      telemetry.disconnect();
      events.disconnect();
      mapWs.disconnect();
    };
  }, []);
}

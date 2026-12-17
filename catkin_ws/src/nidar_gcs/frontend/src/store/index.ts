import { create } from 'zustand';
import { API_BASE } from '@/services/apiBase';
import type {
  DroneState, MissionState, MissionEvent, MissionPhase, AutonomyInfo,
  Survivor, SystemHealth, SubsystemHealth, OccupancyGrid, TrajectoryPoint,
  CameraFrame, SimulationConfig, WallClearance, NextWaypoint,
} from '@/types';

// ─── Defaults ─────────────────────────────────────────────────

/** New clearance feed + the closest approach so far (min over fresh, active samples). */
function withClearance(prevMin: number | null, c: WallClearance | null | undefined) {
  const clearance = c ?? null;
  let clearanceMin = prevMin;
  if (clearance && clearance.fresh && clearance.active && clearance.d !== null
      && (clearanceMin === null || clearance.d < clearanceMin)) {
    clearanceMin = clearance.d;
  }
  return { clearance, clearanceMin };
}

const defaultSimDrone = (): DroneState => ({
  id: 'NIDAR-SIM',
  mode: 'IDLE',
  position: { x: 0, y: 0, z: 0 },
  velocity: { x: 0, y: 0, z: 0 },
  attitude: { roll: 0, pitch: 0, yaw: 0 },
  battery: { voltage: 16.8, current: 0, percentage: 100 },
  connectionStatus: 'DISCONNECTED',
  timestamp: Date.now(),
});

const defaultDisconnectedDrone = (): DroneState => ({
  id: 'NIDAR-01',
  mode: '--',
  position: { x: null, y: null, z: null },
  velocity: { x: null, y: null, z: null },
  attitude: { roll: null, pitch: null, yaw: null },
  battery: { voltage: null, current: null, percentage: null },
  connectionStatus: 'DISCONNECTED',
  timestamp: 0,
});

const defaultHealth = (): SystemHealth => ({
  px4:      { name: 'PX4',       status: 'OFFLINE', lastUpdate: Date.now() },
  ros2:     { name: 'ROS 2',     status: 'OFFLINE', lastUpdate: Date.now() },
  fastlio2: { name: 'FAST-LIO2', status: 'OFFLINE', lastUpdate: Date.now() },
  lidar:    { name: 'LiDAR',     status: 'OFFLINE', lastUpdate: Date.now() },
  imu:      { name: 'IMU',       status: 'OFFLINE', lastUpdate: Date.now() },
  camera:   { name: 'Camera',    status: 'OFFLINE', lastUpdate: Date.now() },
  yolo:     { name: 'YOLO',      status: 'OFFLINE', lastUpdate: Date.now() },
  planner:  { name: 'Planner',   status: 'OFFLINE', lastUpdate: Date.now() },
});

const MISSION_PHASES: MissionPhase[] = [
  { state: 'INIT',              status: 'PENDING' },
  { state: 'TAKEOFF',          status: 'PENDING' },
  { state: 'LOCALIZATION',     status: 'PENDING' },
  { state: 'EXPLORE',          status: 'PENDING' },
  { state: 'SURVIVOR_DETECTED',status: 'PENDING' },
  { state: 'CONTINUE_EXPLORE', status: 'PENDING' },
  { state: 'RETURN',           status: 'PENDING' },
  { state: 'LAND',             status: 'PENDING' },
];

// ─── Simulation Store ─────────────────────────────────────────

/** Competition grid survivors are reported in (arena_grid.yaml): cell (0, 0) = "A1". */
export interface ArenaGrid {
  originX: number;
  originY: number;
  cellSize: number;
  cellsX: number;
  cellsY: number;
}

/** Arena geometry served by the backend (/api/simulation/arena), arena `world` frame, metres. */
export interface ArenaInfo {
  name: string;
  bounds: { x_min: number; x_max: number; y_min: number; y_max: number };
  entry: { x: number; y: number };
  launch_pad: { x: number; y: number };
  grid: ArenaGrid;
}

interface SimState {
  drone: DroneState;
  missionState: MissionState;
  missionPhases: MissionPhase[];
  missionTimer: number;
  autonomy: AutonomyInfo;
  survivors: Survivor[];
  health: SystemHealth;
  camera: CameraFrame;
  simConfig: SimulationConfig;
  events: MissionEvent[];
  map: OccupancyGrid | null;
  trajectory: TrajectoryPoint[];
  arena: ArenaInfo | null;
  clearance: WallClearance | null;
  clearanceMin: number | null;
  nextWaypoint: NextWaypoint | null;
  setNextWaypoint: (w: NextWaypoint | null | undefined) => void;
  setClearance: (c: WallClearance | null | undefined) => void;
  resetClearanceMin: () => void;
  setDrone: (d: Partial<DroneState>) => void;
  setMissionState: (s: MissionState) => void;
  setHealth: (h: Partial<SystemHealth>) => void;
  setSubsystemHealth: (k: keyof SystemHealth, h: Partial<SubsystemHealth>) => void;
  setCamera: (c: Partial<CameraFrame>) => void;
  setSimConfig: (c: Partial<SimulationConfig>) => void;
  addSurvivor: (s: Survivor) => void;
  addEvent: (e: MissionEvent) => void;
  setMissionTimer: (t: number) => void;
  setAutonomy: (a: Partial<AutonomyInfo>) => void;
  advanceMissionPhase: () => void;
  setMissionPhases: (p: MissionPhase[]) => void;
  setSurvivors: (s: Survivor[]) => void;
  setMap: (m: OccupancyGrid | null) => void;
  addTrajectoryPoint: (p: TrajectoryPoint) => void;
  clearTrajectory: () => void;
  setArena: (a: ArenaInfo | null) => void;
}

export const useSimulationStore = create<SimState>()((set, get) => ({
  drone: defaultSimDrone(),
  missionState: 'IDLE',
  missionPhases: MISSION_PHASES.map(p => ({ ...p })),
  missionTimer: 0,
  autonomy: {
    state: 'IDLE', planner: 'FUEL', localization: 'FAST-LIO2',
    currentTarget: '—', distanceToTarget: 0, reason: 'Awaiting simulation start',
  },
  survivors: [],
  health: defaultHealth(),
  camera: { dataUrl: null, width: 640, height: 480, fps: 0, connected: false, boundingBoxes: [], timestamp: Date.now() },
  simConfig: { scenario: 'scenario_01', speed: 1, state: 'STOPPED', px4SitlConnected: false, ros2Connected: false, gazeboConnected: false },
  events: [],
  map: null,
  trajectory: [],
  arena: null,
  clearance: null,
  clearanceMin: null,
  nextWaypoint: null,

  // Telemetry arrives at 10 Hz; keep the old state while nothing changed so subscribers of
  // nextWaypoint do not re-render for identical values.
  setNextWaypoint: (w) => set(s => {
    const n = w ?? null;
    const o = s.nextWaypoint;
    if (n === null && o === null) return s;
    if (n && o && n.x === o.x && n.y === o.y && n.z === o.z && n.source === o.source
        && n.distance === o.distance) return s;
    return { nextWaypoint: n };
  }),
  setDrone: (d) => set(s => ({ drone: { ...s.drone, ...d } })),
  setMissionState: (missionState) => set({ missionState }),
  setHealth: (h) => set(s => ({ health: { ...s.health, ...h } })),
  setSubsystemHealth: (k, h) => set(s => ({ health: { ...s.health, [k]: { ...s.health[k], ...h, lastUpdate: Date.now() } } })),
  setCamera: (c) => set(s => ({ camera: { ...s.camera, ...c } })),
  setSimConfig: (c) => set(s => ({ simConfig: { ...s.simConfig, ...c } })),
  addSurvivor: (survivor) => set(s => ({ survivors: [...s.survivors.filter(x => x.id !== survivor.id), survivor] })),
  addEvent: (e) => set(s => ({ events: [e, ...s.events].slice(0, 200) })),
  setMissionTimer: (missionTimer) => set({ missionTimer }),
  setAutonomy: (a) => set(s => ({ autonomy: { ...s.autonomy, ...a } })),
  advanceMissionPhase: () => {
    const phases = [...get().missionPhases];
    const activeIdx = phases.findIndex(p => p.status === 'ACTIVE');
    if (activeIdx >= 0) {
      phases[activeIdx] = { ...phases[activeIdx], status: 'COMPLETE' };
      if (activeIdx + 1 < phases.length)
        phases[activeIdx + 1] = { ...phases[activeIdx + 1], status: 'ACTIVE' };
    } else {
      const pendingIdx = phases.findIndex(p => p.status === 'PENDING');
      if (pendingIdx >= 0)
        phases[pendingIdx] = { ...phases[pendingIdx], status: 'ACTIVE' };
    }
    set({ missionPhases: phases });
  },
  setMissionPhases: (missionPhases) => set({ missionPhases }),
  setSurvivors: (survivors) => set({ survivors }),
  setMap: (map) => set({ map }),
  addTrajectoryPoint: (p) => set(s => ({ trajectory: [...s.trajectory, p].slice(-3000) })),
  clearTrajectory: () => set({ trajectory: [] }),
  setArena: (arena) => set({ arena }),
  setClearance: (c) => set(s => withClearance(s.clearanceMin, c)),
  resetClearanceMin: () => set({ clearanceMin: null }),
}));

// ─── Hardware Store ────────────────────────────────────────────

/** CONNECT: the ROS link to the drone's onboard stack (its ROS master runs on the Jetson). */
export interface DroneConnectionConfig {
  host?: string;          // the Jetson's Wi-Fi address
  ros_port?: number;      // its ROS master, 11311
  gcs_ip?: string;        // this machine's address the Jetson reaches back; empty = automatic
  drone_name?: string;
}

/** One pre-flight check of the onboard commander (nidar_hardware/mission_commander.py). */
export interface OnboardCheck {
  id: string;
  label: string;
  ok: boolean;
  detail: string;
}

/** /nidar/onboard/status, forwarded by the GCS backend. */
export interface OnboardStatus {
  ready: boolean;
  reason: string;
  busy: boolean;
  mission_phase: string | null;
  armed: boolean | null;
  mode: string | null;
  ev_ctrl: number | null;
  battery_pct: number | null;
  checks?: OnboardCheck[];
  ages?: Record<string, number>;
}

export type OnboardAction = 'takeoff' | 'abort' | 'land';

export type LinkStatus = 'DISCONNECTED' | 'CONNECTING' | 'CONNECTED' | 'DEGRADED';

/** The MAVLink link (telemetry radio on the FC's TELEM1, or UDP / TCP). */
export interface RadioConnectionConfig {
  device: string;         // /dev/ttyUSB0, COM5, udpin:0.0.0.0:14560, tcp:192.168.144.11:5760
  baud?: number;          // serial only; the radio's serial speed (SiK default 57600)
  qgc_mirror?: boolean;   // serial only: QGroundControl gets the same traffic on UDP 14550
}

/** Both links as the backend reports them (HardwareService). */
export interface HardwareLinks {
  ros: LinkStatus;
  radio: LinkStatus;
  radioDevice: string | null;
  rssi: { rssi: number; remrssi: number; noise: number; remnoise: number } | null;
}

export interface CommandResult {
  action: OnboardAction;
  ok: boolean;
  detail: string;
  timestamp: number;
}

export interface HWState {
  hwConnectionState: 'DISCONNECTED' | 'CONNECTING' | 'CONNECTED' | 'DEGRADED' | 'ERROR';
  connectionError: string | null;
  drone: DroneState;
  missionState: MissionState;
  missionPhases: MissionPhase[];
  missionTimer: number;
  autonomy: AutonomyInfo;
  health: SystemHealth;
  camera: CameraFrame;
  map: OccupancyGrid | null;
  survivors: Survivor[];
  trajectory: TrajectoryPoint[];
  events: MissionEvent[];
  emergencyAborted: boolean;
  onboard: OnboardStatus | null;
  armed: boolean;
  arena: ArenaInfo | null;
  clearance: WallClearance | null;
  clearanceMin: number | null;
  setClearance: (c: WallClearance | null | undefined) => void;
  resetClearanceMin: () => void;
  lastCommand: CommandResult | null;
  commandPending: OnboardAction | null;
  links: HardwareLinks;
  /** The last failed CONNECT of either link, shown in the Connect dialog. */
  linkError: { link: 'ros' | 'radio'; message: string } | null;
  setLinks: (l: HardwareLinks) => void;
  connectRadio: (config: RadioConnectionConfig) => Promise<boolean>;
  disconnectRadio: () => Promise<void>;
  disconnectWifi: () => Promise<void>;
  setOnboard: (o: OnboardStatus | null) => void;
  setArmed: (a: boolean) => void;
  setArena: (a: ArenaInfo | null) => void;
  setSurvivors: (s: Survivor[]) => void;
  setMissionPhases: (p: MissionPhase[]) => void;
  setEmergencyAborted: (a: boolean) => void;
  clearTrajectory: () => void;
  sendCommand: (action: OnboardAction) => Promise<CommandResult>;
  setDrone: (d: Partial<DroneState>) => void;
  setMissionState: (s: MissionState) => void;
  setHealth: (h: Partial<SystemHealth>) => void;
  setSubsystemHealth: (k: keyof SystemHealth, h: Partial<SubsystemHealth>) => void;
  setCamera: (c: Partial<CameraFrame>) => void;
  setMap: (m: OccupancyGrid | null) => void;
  addTrajectoryPoint: (p: TrajectoryPoint) => void;
  addSurvivor: (s: Survivor) => void;
  addEvent: (e: MissionEvent) => void;
  setMissionTimer: (t: number) => void;
  setAutonomy: (a: Partial<AutonomyInfo>) => void;
  triggerEmergencyAbort: () => void;
  advanceMissionPhase: () => void;
  connectDrone: (config?: DroneConnectionConfig) => Promise<boolean>;
  disconnectDrone: () => Promise<void>;
  setConnectionState: (state: HWState['hwConnectionState'], error?: string | null) => void;
  isConnectModalOpen: boolean;
  setConnectModalOpen: (open: boolean) => void;
}

/** POST a CONNECT request: null when the link is up, else why not. */
async function postLink(url: string, body: object): Promise<string | null> {
  try {
    const res = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    });
    const data = await res.json().catch(() => ({}));
    if (res.ok && data.connected) return null;
    return data.error || data.detail || `HTTP ${res.status}: connection refused`;
  } catch (err: any) {
    return err?.message || 'GCS backend unreachable';
  }
}

export const useHardwareStore = create<HWState>()((set, get) => ({
  isConnectModalOpen: false,
  setConnectModalOpen: (open: boolean) => set({ isConnectModalOpen: open }),
  hwConnectionState: 'DISCONNECTED',
  connectionError: null,
  drone: defaultDisconnectedDrone(),
  missionState: 'IDLE',
  missionPhases: MISSION_PHASES.map(p => ({ ...p })),
  missionTimer: 0,
  autonomy: {
    state: 'IDLE', planner: '--', localization: '--',
    currentTarget: '--', distanceToTarget: 0, reason: 'DRONE DISCONNECTED — Awaiting hardware connection',
  },
  survivors: [],
  health: defaultHealth(),
  camera: { dataUrl: null, width: 1280, height: 720, fps: 0, connected: false, boundingBoxes: [], timestamp: 0 },
  map: null,
  trajectory: [],
  events: [],
  emergencyAborted: false,
  onboard: null,
  armed: false,
  arena: null,
  clearance: null,
  clearanceMin: null,
  lastCommand: null,
  commandPending: null,
  links: { ros: 'DISCONNECTED', radio: 'DISCONNECTED', radioDevice: null, rssi: null },
  linkError: null,

  setLinks: (links) => set({ links }),
  connectRadio: async (config) => {
    set({ linkError: null, links: { ...get().links, radio: 'CONNECTING' } });
    const err = await postLink(`${API_BASE}/api/hardware/radio/connect`, config);
    if (err) {
      set({ linkError: { link: 'radio', message: err }, links: { ...get().links, radio: 'DISCONNECTED' } });
      return false;
    }
    return true;
  },
  disconnectWifi: async () => {
    try {
      await fetch(`${API_BASE}/api/hardware/wifi/disconnect`, { method: 'POST' });
    } catch {
      // backend gone: the link is gone with it
    }
  },
  disconnectRadio: async () => {
    try {
      await fetch(`${API_BASE}/api/hardware/radio/disconnect`, { method: 'POST' });
    } catch {
      // backend gone: the link is gone with it
    }
  },
  setOnboard: (onboard) => set({ onboard }),
  setArmed: (armed) => set({ armed }),
  setArena: (arena) => set({ arena }),
  setClearance: (c) => set(s => withClearance(s.clearanceMin, c)),
  resetClearanceMin: () => set({ clearanceMin: null }),
  setSurvivors: (survivors) => set({ survivors }),
  setMissionPhases: (missionPhases) => set({ missionPhases }),
  setEmergencyAborted: (emergencyAborted) => set({ emergencyAborted }),
  clearTrajectory: () => set({ trajectory: [] }),
  sendCommand: async (action) => {
    // The backend narrates the request and the commander's answer on the event timeline.
    set({ commandPending: action });
    let result: CommandResult;
    try {
      const res = await fetch(`${API_BASE}/api/hardware/command`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action }),
      });
      const data = await res.json().catch(() => ({}));
      result = { action, ok: !!data.ok, detail: data.detail || data.error || `HTTP ${res.status}`,
                 timestamp: Date.now() };
    } catch (err: any) {
      result = { action, ok: false, detail: err?.message || 'GCS backend unreachable', timestamp: Date.now() };
    }
    set({ lastCommand: result, commandPending: null });
    return result;
  },

  setDrone: (d) => set(s => ({ drone: { ...s.drone, ...d } })),
  setMissionState: (missionState) => set({ missionState }),
  setHealth: (h) => set(s => ({ health: { ...s.health, ...h } })),
  setSubsystemHealth: (k, h) => set(s => ({ health: { ...s.health, [k]: { ...s.health[k], ...h, lastUpdate: Date.now() } } })),
  setCamera: (c) => set(s => ({ camera: { ...s.camera, ...c } })),
  setMap: (map) => set({ map }),
  addTrajectoryPoint: (p) => set(s => ({ trajectory: [...s.trajectory, p].slice(-500) })),
  addSurvivor: (survivor) => set(s => ({ survivors: [...s.survivors.filter(x => x.id !== survivor.id), survivor] })),
  addEvent: (e) => set(s => ({ events: [e, ...s.events].slice(0, 200) })),
  setMissionTimer: (missionTimer) => set({ missionTimer }),
  setAutonomy: (a) => set(s => ({ autonomy: { ...s.autonomy, ...a } })),
  triggerEmergencyAbort: () => {
    // The backend reports whether the commander took it (and lands with PX4 if it did not).
    void get().sendCommand('abort');
  },
  advanceMissionPhase: () => {
    const phases = [...get().missionPhases];
    const activeIdx = phases.findIndex(p => p.status === 'ACTIVE');
    if (activeIdx >= 0) {
      phases[activeIdx] = { ...phases[activeIdx], status: 'COMPLETE' };
      if (activeIdx + 1 < phases.length)
        phases[activeIdx + 1] = { ...phases[activeIdx + 1], status: 'ACTIVE' };
    } else {
      const pendingIdx = phases.findIndex(p => p.status === 'PENDING');
      if (pendingIdx >= 0)
        phases[pendingIdx] = { ...phases[pendingIdx], status: 'ACTIVE' };
    }
    set({ missionPhases: phases });
  },

  setConnectionState: (hwConnectionState, connectionError = null) => {
    set({
      hwConnectionState,
      connectionError,
      drone: {
        ...get().drone,
        connectionStatus: hwConnectionState,
      },
    });
  },

  connectDrone: async (config?: DroneConnectionConfig) => {
    // The Wi-Fi ROS link. With the radio already streaming, a failure here leaves the page
    // connected (over the radio) and only reports the error in the Connect dialog.
    const { setConnectionState } = get();
    const radioUp = get().links.radio === 'CONNECTED';
    set({ linkError: null, links: { ...get().links, ros: 'CONNECTING' } });
    if (!radioUp) setConnectionState('CONNECTING', null);
    const err = await postLink(`${API_BASE}/api/hardware/connect`, config || {});
    if (err) {
      set({ linkError: { link: 'ros', message: err }, links: { ...get().links, ros: 'DISCONNECTED' } });
      if (!radioUp) setConnectionState('ERROR', err);
      return false;
    }
    // Events come from the backend's timeline (useHardwareBackend).
    setConnectionState('CONNECTED', null);
    return true;
  },

  disconnectDrone: async () => {
    try {
      await fetch(`${API_BASE}/api/hardware/disconnect`, { method: 'POST' });
    } catch {
      // backend gone: the link is gone with it
    }
    set({
      hwConnectionState: 'DISCONNECTED',
      connectionError: null,
      linkError: null,
      links: { ros: 'DISCONNECTED', radio: 'DISCONNECTED', radioDevice: null, rssi: null },
      drone: defaultDisconnectedDrone(),
      health: defaultHealth(),
      map: null,
      trajectory: [],
      survivors: [],
      onboard: null,
      armed: false,
      emergencyAborted: false,
      missionState: 'IDLE',
      missionTimer: 0,
      missionPhases: MISSION_PHASES.map(p => ({ ...p })),
      camera: { dataUrl: null, width: 1280, height: 720, fps: 0, connected: false, boundingBoxes: [], timestamp: 0 },
      autonomy: {
        state: 'IDLE', planner: '--', localization: '--',
        currentTarget: '--', distanceToTarget: 0, reason: 'DRONE DISCONNECTED',
      },
    });
  },
}));

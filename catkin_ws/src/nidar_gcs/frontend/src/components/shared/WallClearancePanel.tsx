import { PanelHeader, TelemetryValue } from '@/components/shared';
import type { WallClearance } from '@/types';

/**
 * WALL CLEARANCE — how close the vehicle is to a wall, from the flight envelope guard
 * (/nidar/guard/clearance via the GCS bridge). Shared by the Simulation and Hardware sidebars.
 *
 * Nearest distance in big digits (green > slow radius, amber between hard and slow, red below
 * hard), a 12-sector ring around the vehicle (nose up, hatched = from the rear memory), the
 * guard's state chips and the closest approach of this flight. "--" while there is no data.
 */

const GREEN = '#00FF41';
const AMBER = '#FFB000';
const RED = '#FF003C';
const CYAN = '#00F0FF';
const DIM = '#71717A';

function distColor(d: number, hard: number, slow: number): string {
  return d > slow ? GREEN : d >= hard ? AMBER : RED;
}

// Sector i is centred i*30 deg counter-clockwise from the nose (0 = nose, 3 = left, 6 = rear).
const CX = 50, CY = 50, R0 = 15, R1 = 45;
function pt(r: number, deg: number): string {
  const a = (deg * Math.PI) / 180;
  return `${(CX - r * Math.sin(a)).toFixed(2)},${(CY - r * Math.cos(a)).toFixed(2)}`;
}
function wedge(i: number): string {
  const a0 = i * 30 - 15, a1 = i * 30 + 15;
  return `M ${pt(R0, a0)} L ${pt(R1, a0)} A ${R1} ${R1} 0 0 0 ${pt(R1, a1)} L ${pt(R0, a1)} A ${R0} ${R0} 0 0 1 ${pt(R0, a0)} Z`;
}

function Chip({ label, on, color }: { label: string; on: boolean; color: string }) {
  return (
    <span
      className="text-[9px] font-mono tracking-wider uppercase px-1.5 py-0.5 rounded-sm"
      style={on
        ? { color, border: `1px solid ${color}`, background: `${color}1f`, fontWeight: 600 }
        : { color: DIM, border: '1px solid #27272A' }}
    >
      {label}
    </span>
  );
}

interface Props {
  clearance: WallClearance | null;
  minD: number | null;
}

export function WallClearancePanel({ clearance: c, minD }: Props) {
  const live = !!c && c.fresh && c.active;
  const d = live && c!.d !== null ? c!.d : null;
  const hard = c?.hard ?? 0.4;
  const slow = c?.slow ?? 0.85;
  const col = d !== null ? distColor(d, hard, slow) : DIM;
  const sec = live && c!.sec && c!.sec.length === 12 ? c!.sec : null;
  const mem = c?.mem ?? [];
  const stale = !!c && !live;
  const staleWhy = !c ? '' : !c.fresh ? 'NO FEED' : c.state === 'OFF' ? 'GUARD OFF'
    : c.state === 'NO_SCAN' ? 'NO SCAN' : 'SCAN STALE';
  const brake = c?.brake ?? 0;
  const bearing = live && c!.bear !== null ? c!.bear : null;

  return (
    <div style={{ borderBottom: '1px solid #27272A' }}>
      <PanelHeader
        title="WALL CLEARANCE"
        accent={CYAN}
        right={stale ? (
          <span className="text-[8px] font-mono tracking-wider" style={{ color: AMBER }}>{staleWhy}</span>
        ) : undefined}
      />
      <div className="px-3 py-2">
        <div className="flex items-center justify-between">
          <div>
            <div className="flex items-baseline gap-1">
              <span className="text-[30px] leading-none font-mono font-bold tabular-nums" style={{ color: col, textShadow: d !== null ? `0 0 10px ${col}55` : undefined }}>
                {d !== null ? d.toFixed(2) : '--'}
              </span>
              {d !== null && <span className="text-[10px] font-mono text-muted">m</span>}
            </div>
            <div className="text-[9px] font-mono text-muted uppercase tracking-wider mt-1">
              {d !== null
                ? `NEAREST WALL${bearing !== null ? `  ${bearing >= 0 ? '+' : ''}${Math.round(bearing)}°` : ''}`
                : c ? 'NO WALL IN RANGE' : 'NO DATA'}
            </div>
          </div>
          <svg viewBox="0 0 100 100" width="92" height="92" role="img" aria-label="Wall distance per sector">
            <defs>
              <pattern id="wc-mem" width="4" height="4" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
                <line x1="0" y1="0" x2="0" y2="4" stroke="#E4E4E7" strokeWidth="1.4" opacity="0.55" />
              </pattern>
            </defs>
            <circle cx={CX} cy={CY} r={R1 + 1.5} fill="none" stroke="#3f3f46" strokeWidth="0.6" />
            {Array.from({ length: 12 }, (_, i) => {
              const v = sec ? sec[i] : null;
              const fill = v === null || v === undefined ? '#212125' : distColor(v, hard, slow);
              const fromMem = !!(sec && mem[i]);
              return (
                <g key={i}>
                  <path d={wedge(i)} fill={fill} fillOpacity={v === null || v === undefined ? 1 : 0.85}
                        stroke="#0A0A0B" strokeWidth="0.8" />
                  {fromMem && <path d={wedge(i)} fill="url(#wc-mem)" stroke={CYAN} strokeWidth="0.8" strokeDasharray="2 1.5" />}
                </g>
              );
            })}
            {bearing !== null && (
              <line x1={pt(R0, bearing).split(',')[0]} y1={pt(R0, bearing).split(',')[1]}
                    x2={pt(R1 + 3, bearing).split(',')[0]} y2={pt(R1 + 3, bearing).split(',')[1]}
                    stroke={col} strokeWidth="2" strokeLinecap="round" />
            )}
            {/* vehicle, nose up */}
            <path d={`M ${CX} ${CY - 9} L ${CX + 5} ${CY + 6} L ${CX} ${CY + 3} L ${CX - 5} ${CY + 6} Z`}
                  fill="#E4E4E7" />
          </svg>
        </div>
        <div className="flex flex-wrap gap-1 mt-2">
          <Chip label="CAP" on={live && !!c!.cap} color={AMBER} />
          <Chip label={brake > 0.05 ? `BRAKE ${brake.toFixed(1)}` : 'BRAKE'} on={live && (brake > 0.05 || !!c!.urgent)}
                color={c?.urgent ? RED : AMBER} />
          <Chip label="PUSH" on={live && !!c!.push} color={RED} />
          <Chip label="CLAMP" on={live && !!c!.clamp} color={AMBER} />
          <Chip label={`REAR CAP${live && (c!.rear_n ?? 0) > 0 ? ` · ${c!.rear_n}` : ''}`} on={live && !!c!.rear_cap} color={CYAN} />
          <Chip label="STALE" on={stale} color={AMBER} />
        </div>
        <div className="mt-1">
          <TelemetryValue
            label="MIN THIS FLIGHT"
            value={minD !== null ? minD.toFixed(2) : '--'}
            unit={minD !== null ? 'm' : undefined}
            color={minD !== null ? distColor(minD, hard, slow) : '#E4E4E7'}
          />
        </div>
        <p className="text-[9px] font-mono text-disabled leading-snug">
          HARD {hard.toFixed(2)} m · SLOW {slow.toFixed(2)} m{sec && mem.some(Boolean) ? ' · HATCHED = REAR MEMORY' : ''}
        </p>
      </div>
    </div>
  );
}

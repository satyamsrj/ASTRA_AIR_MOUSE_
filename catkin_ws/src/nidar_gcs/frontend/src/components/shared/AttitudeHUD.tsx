import { memo } from 'react';
import { Compass } from 'lucide-react';
import type { Attitude, Vec3 } from '@/types';
import { PanelHeader } from './index';

interface AttitudeHUDProps {
  attitude: Attitude;
  position: Vec3;
  velocity: Vec3;
  accent?: string;
}

const RAD2DEG = 180 / Math.PI;

export const AttitudeHUD = memo(function AttitudeHUD({
  attitude,
  position,
  velocity,
  accent = '#00F0FF',
}: AttitudeHUDProps) {
  const hasAttitude = attitude.roll !== null && attitude.pitch !== null && attitude.yaw !== null;
  const rollDeg = hasAttitude ? attitude.roll! * RAD2DEG : 0;
  const pitchDeg = hasAttitude ? attitude.pitch! * RAD2DEG : 0;
  const yawDegRaw = hasAttitude ? attitude.yaw! * RAD2DEG : 0;
  const headingDeg = ((yawDegRaw % 360) + 360) % 360;

  const speed =
    velocity.x !== null && velocity.y !== null
      ? Math.hypot(velocity.x, velocity.y)
      : null;
  const alt = position.z;

  // Clamp pitch shift inside the artificial horizon circle
  const pitchOffset = Math.max(-24, Math.min(24, pitchDeg * 0.9));

  return (
    <div style={{ borderBottom: '1px solid #27272A' }}>
      <PanelHeader
        title="FLIGHT HUD"
        accent={accent}
        right={
          <span
            className="text-[9px] font-mono tracking-wider uppercase"
            style={{ color: hasAttitude ? '#00FF41' : '#71717A' }}
          >
            {hasAttitude ? 'LIVE ATT' : 'STANDBY'}
          </span>
        }
      />

      <div className="px-3 py-2.5 flex items-center gap-3">
        {/* Artificial Horizon SVG */}
        <div
          className="relative flex-shrink-0 rounded-full overflow-hidden"
          style={{
            width: 84,
            height: 84,
            border: `1px solid ${hasAttitude ? `${accent}55` : '#27272A'}`,
            background: '#09090B',
          }}
        >
          <svg viewBox="0 0 100 100" className="w-full h-full">
            <defs>
              <clipPath id="hudClip">
                <circle cx="50" cy="50" r="46" />
              </clipPath>
            </defs>

            <g clipPath="url(#hudClip)">
              {/* Rotating & pitching sky/ground */}
              <g
                transform={`translate(50, 50) rotate(${-rollDeg}) translate(0, ${pitchOffset})`}
                style={{ transition: 'transform 80ms linear' }}
              >
                <rect x="-80" y="-80" width="160" height="80" fill="rgba(0, 240, 255, 0.08)" />
                <rect x="-80" y="0" width="160" height="80" fill="rgba(255, 176, 0, 0.07)" />
                <line x1="-70" y1="0" x2="70" y2="0" stroke={hasAttitude ? accent : '#3F3F46'} strokeWidth="1.2" />
                {/* Pitch ladder ticks */}
                {[-18, -9, 9, 18].map((y) => (
                  <line
                    key={y}
                    x1="-14"
                    y1={y}
                    x2="14"
                    y2={y}
                    stroke="#52525B"
                    strokeWidth="0.9"
                    strokeDasharray="4 4"
                  />
                ))}
              </g>
            </g>

            {/* Fixed aircraft boresight reticle */}
            <path
              d="M 28 50 L 42 50 L 46 54 M 54 54 L 58 50 L 72 50"
              fill="none"
              stroke="#FFB000"
              strokeWidth="1.8"
              strokeLinecap="round"
            />
            <circle cx="50" cy="50" r="1.8" fill="#FFB000" />
            <circle cx="50" cy="50" r="46" fill="none" stroke="#27272A" strokeWidth="1.5" />
          </svg>
        </div>

        {/* Heading, Speed, Altitude Readouts */}
        <div className="flex-1 min-w-0 flex flex-col gap-1.5 font-mono">
          <div className="flex items-center justify-between text-[10px]">
            <span className="flex items-center gap-1 text-muted uppercase tracking-wider">
              <Compass size={10} color={accent} /> HDG
            </span>
            <span className="font-semibold tabular-nums" style={{ color: hasAttitude ? accent : '#71717A' }}>
              {hasAttitude ? `${headingDeg.toFixed(0).padStart(3, '0')}°` : '---°'}
            </span>
          </div>

          <div className="flex items-center justify-between text-[10px]">
            <span className="text-muted uppercase tracking-wider">ALT</span>
            <span className="font-semibold tabular-nums text-text">
              {alt !== null ? `${alt.toFixed(2)} m` : '--'}
            </span>
          </div>

          <div className="flex items-center justify-between text-[10px]">
            <span className="text-muted uppercase tracking-wider">SPD</span>
            <span className="font-semibold tabular-nums text-text">
              {speed !== null ? `${speed.toFixed(2)} m/s` : '--'}
            </span>
          </div>

          <div className="flex items-center justify-between text-[9px] text-disabled">
            <span>R {hasAttitude ? `${rollDeg.toFixed(1)}°` : '--'}</span>
            <span>P {hasAttitude ? `${pitchDeg.toFixed(1)}°` : '--'}</span>
          </div>
        </div>
      </div>
    </div>
  );
});

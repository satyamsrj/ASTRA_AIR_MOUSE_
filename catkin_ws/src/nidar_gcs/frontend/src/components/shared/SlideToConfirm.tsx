import { memo, useEffect, useRef, useState } from 'react';
import { motion, AnimatePresence } from 'motion/react';
import { ChevronRight, ShieldAlert, X } from 'lucide-react';

export interface PendingConfirmation {
  id: string;
  label: string;
  detail?: string;
  severity: 'nav' | 'caution' | 'critical';
  onConfirm: () => void;
}

interface SlideToConfirmProps {
  action: PendingConfirmation | null;
  onCancel: () => void;
}

const SEVERITY_COLORS = {
  nav:      { accent: '#0D9488', trackBg: 'rgba(13, 148, 136, 0.12)', border: '#0D9488' },
  caution:  { accent: '#D97706', trackBg: 'rgba(217, 119, 6, 0.12)', border: '#D97706' },
  critical: { accent: '#DC2626', trackBg: 'rgba(220, 38, 38, 0.12)', border: '#DC2626' },
};

export const SlideToConfirm = memo(function SlideToConfirm({ action, onCancel }: SlideToConfirmProps) {
  const trackRef = useRef<HTMLDivElement>(null);
  const [pct, setPct] = useState(0);
  const [dragging, setDragging] = useState(false);

  useEffect(() => {
    setPct(0);
    setDragging(false);
    if (!action) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') onCancel();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [action, onCancel]);

  const computePct = (clientX: number) => {
    const el = trackRef.current;
    if (!el) return 0;
    const r = el.getBoundingClientRect();
    const usable = Math.max(1, r.width - 42);
    return Math.max(0, Math.min(1, (clientX - r.left - 21) / usable));
  };

  const onPointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    e.currentTarget.setPointerCapture(e.pointerId);
    setDragging(true);
    setPct(computePct(e.clientX));
  };

  const onPointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (!dragging) return;
    const next = computePct(e.clientX);
    setPct(next);
    if (next >= 0.88 && action) {
      setDragging(false);
      setPct(1);
      action.onConfirm();
      onCancel();
    }
  };

  const onPointerUp = () => {
    if (!dragging) return;
    setDragging(false);
    if (pct < 0.88) {
      setPct(0);
    }
  };

  const theme = action ? SEVERITY_COLORS[action.severity] : SEVERITY_COLORS.nav;

  return (
    <AnimatePresence>
      {action && (
        <motion.div
          key={action.id}
          initial={{ opacity: 0, y: 16, scale: 0.97 }}
          animate={{ opacity: 1, y: 0, scale: 1 }}
          exit={{ opacity: 0, y: 14, scale: 0.97 }}
          transition={{ duration: 0.16, ease: 'easeOut' }}
          className="glass-panel rounded-lg p-2.5 w-[360px] max-w-[92vw]"
          style={{ borderColor: theme.border, boxShadow: '0 4px 14px rgba(15, 23, 42, 0.12)' }}
        >
          <div className="flex items-center justify-between gap-2 mb-2 px-0.5">
            <div className="flex items-center gap-2 min-w-0">
              {action.severity === 'critical' && (
                <ShieldAlert size={14} color={theme.accent} className="shrink-0" />
              )}
              <div className="min-w-0">
                <div className="text-[11px] font-mono font-bold tracking-wider uppercase truncate" style={{ color: theme.accent }}>
                  {action.label}
                </div>
                {action.detail && (
                  <div className="text-[10px] font-mono text-muted truncate">{action.detail}</div>
                )}
              </div>
            </div>
            <button
              type="button"
              onClick={onCancel}
              title="Cancel (Esc)"
              className="w-6 h-6 rounded flex items-center justify-center text-muted hover:text-text hover:bg-[#EEF2F6] transition-colors shrink-0"
            >
              <X size={13} />
            </button>
          </div>

          <div
            ref={trackRef}
            onPointerDown={onPointerDown}
            onPointerMove={onPointerMove}
            onPointerUp={onPointerUp}
            onPointerCancel={onPointerUp}
            className="relative h-9 rounded-md overflow-hidden select-none touch-none cursor-grab active:cursor-grabbing flex items-center justify-center"
            style={{
              background: '#F8FAFC',
              border: `1px solid ${theme.border}`,
            }}
          >
            <div
              className="absolute inset-y-0 left-0 pointer-events-none"
              style={{
                width: `${Math.max(12, pct * 100)}%`,
                background: theme.trackBg,
                transition: dragging ? 'none' : 'width 200ms ease-out',
              }}
            />

            <span className="relative z-10 text-[10px] font-mono font-semibold tracking-[0.2em] uppercase text-muted pointer-events-none">
              SLIDE TO CONFIRM
            </span>

            <div
              className="absolute top-1 bottom-1 w-9 rounded flex items-center justify-center pointer-events-none"
              style={{
                left: `calc(${pct * 100}% - ${pct * 38}px + 2px)`,
                background: theme.accent,
                color: '#FFFFFF',
                transition: dragging ? 'none' : 'left 200ms ease-out',
              }}
            >
              <ChevronRight size={16} strokeWidth={2.8} />
            </div>
          </div>
        </motion.div>
      )}
    </AnimatePresence>
  );
});

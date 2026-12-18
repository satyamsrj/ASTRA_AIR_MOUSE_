import { memo, useEffect, useMemo, useRef, useState } from 'react';
import { Pause, Play, Search, X } from 'lucide-react';
import type { MissionEvent } from '@/types';

type Level = MissionEvent['level'];

const LEVELS: { id: Level; label: string; color: string }[] = [
  { id: 'INFO',    label: 'INFO',  color: '#475569' },
  { id: 'SUCCESS', label: 'OK',    color: '#059669' },
  { id: 'WARN',    label: 'WARN',  color: '#D97706' },
  { id: 'ERROR',   label: 'ERROR', color: '#DC2626' },
];
const LEVEL_COLOR: Record<string, string> = Object.fromEntries(LEVELS.map(l => [l.id, l.color]));
const LEVEL_RANK: Record<string, number> = { INFO: 0, SUCCESS: 1, WARN: 2, ERROR: 3 };

/** Rows shown before "show more" (the store keeps the last 200 events). */
const PAGE = 80;
/** A repeat merges into an earlier row only if that row is among the newest this many rows, so
 *  two alternating floods (WALL CLOSE / CLEARANCE_PUSH) each collapse into one row. */
const MERGE_WINDOW = 8;

interface Row {
  key: string;
  level: Level;
  count: number;
  last: MissionEvent;
  firstTs: number;
}

/** Message with every number replaced, so "WALL CLOSE 0.38 M (HARD 0.30 M)" and
 *  "WALL CLOSE 0.41 M (HARD 0.30 M)" are the same message. */
const messageKey = (m: string) => m.replace(/-?\d+(\.\d+)?/g, '#').replace(/\s+/g, ' ').trim();

/** Events arrive newest first (the store prepends). Rows are returned newest first as well. */
export function collapseEvents(events: MissionEvent[]): Row[] {
  const rows: Row[] = [];
  for (let i = events.length - 1; i >= 0; i--) {          // oldest -> newest
    const e = events[i];
    const key = messageKey(e.message);
    let hit: Row | undefined;
    for (let j = rows.length - 1; j >= 0 && j >= rows.length - MERGE_WINDOW; j--) {
      if (rows[j].key === key) { hit = rows[j]; break; }
    }
    if (hit) {
      hit.count += 1;
      hit.last = e;
      if ((LEVEL_RANK[e.level] ?? 0) > (LEVEL_RANK[hit.level] ?? 0)) hit.level = e.level;
      // a merged row moves to the newest position so the list stays in order of last occurrence
      rows.splice(rows.indexOf(hit), 1);
      rows.push(hit);
    } else {
      rows.push({ key, level: e.level, count: 1, last: e, firstTs: e.timestamp });
    }
  }
  return rows.reverse();
}

const hms = (t: number) => {
  const d = new Date(t);
  const p = (n: number) => String(n).padStart(2, '0');
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
};

const EventRow = memo(function EventRow({ row }: { row: Row }) {
  const color = LEVEL_COLOR[row.level] ?? '#475569';
  return (
    <div className="flex items-start gap-2 py-1 px-1 border-b" style={{ borderColor: '#E2E8F0' }}
         title={row.count > 1 ? `${row.count} similar messages, ${hms(row.firstTs)} to ${hms(row.last.timestamp)}` : undefined}>
      <span className="w-[3px] self-stretch rounded-sm flex-shrink-0" style={{ background: color, opacity: row.level === 'INFO' ? 0.35 : 0.9 }} />
      <span className="text-[10px] font-mono text-muted flex-shrink-0 pt-px tabular-nums">{hms(row.last.timestamp)}</span>
      <span className="text-[11px] font-mono leading-snug flex-1 min-w-0 break-words" style={{ color }}>
        {row.last.message}
      </span>
      {row.count > 1 && (
        <span className="text-[10px] font-mono font-semibold flex-shrink-0 px-1.5 rounded tabular-nums"
              style={{ color, background: `${color}1A` }}>
          ×{row.count}
        </span>
      )}
    </div>
  );
});

interface EventTimelineProps {
  events: MissionEvent[];
  maxHeight?: string;
}

export function EventTimeline({ events, maxHeight = '200px' }: EventTimelineProps) {
  const [enabled, setEnabled] = useState<Record<string, boolean>>({ INFO: true, SUCCESS: true, WARN: true, ERROR: true });
  const [query, setQuery] = useState('');
  const [paused, setPaused] = useState(false);
  const [limit, setLimit] = useState(PAGE);
  const scroller = useRef<HTMLDivElement>(null);

  const counts = useMemo(() => {
    const c: Record<string, number> = { INFO: 0, SUCCESS: 0, WARN: 0, ERROR: 0 };
    for (const e of events) c[e.level] = (c[e.level] ?? 0) + 1;
    return c;
  }, [events]);

  const rows = useMemo(() => {
    const q = query.trim().toLowerCase();
    const filtered = events.filter(e => enabled[e.level] !== false && (!q || e.message.toLowerCase().includes(q)));
    return collapseEvents(filtered);
  }, [events, enabled, query]);

  // Newest first: "live" means pinned to the top. While paused the list is left where it is.
  const newest = rows.length ? rows[0].last.id + rows[0].count : '';
  useEffect(() => {
    if (!paused && scroller.current) scroller.current.scrollTop = 0;
  }, [newest, paused]);

  const shown = rows.slice(0, limit);

  return (
    <div className="flex flex-col h-full min-h-0" style={{ maxHeight }}>
      <div className="flex items-center gap-1.5 px-1 py-1.5 border-b flex-shrink-0 flex-wrap" style={{ borderColor: '#E2E8F0' }}>
        {LEVELS.map(l => (
          <button key={l.id} type="button"
                  onClick={() => setEnabled(s => ({ ...s, [l.id]: !s[l.id] }))}
                  className="text-[9px] font-mono tracking-wider px-1.5 py-0.5 rounded border transition-colors tabular-nums"
                  style={enabled[l.id]
                    ? { color: l.color, borderColor: `${l.color}55`, background: `${l.color}14` }
                    : { color: '#64748B', borderColor: '#E2E8F0', background: 'transparent' }}
                  aria-pressed={enabled[l.id]}>
            {l.label} {counts[l.id] ?? 0}
          </button>
        ))}
        <div className="flex items-center gap-1 flex-1 min-w-[90px] max-w-[220px] ml-1 px-1.5 rounded border" style={{ borderColor: '#CBD5E1', background: '#F8FAFC' }}>
          <Search size={10} className="text-muted flex-shrink-0" />
          <input value={query} onChange={e => setQuery(e.target.value)} placeholder="search"
                 className="bg-transparent outline-none text-[10px] font-mono text-text py-0.5 w-full min-w-0" />
          {query && (
            <button type="button" onClick={() => setQuery('')} aria-label="clear search" className="text-muted hover:text-text">
              <X size={10} />
            </button>
          )}
        </div>
        <button type="button" onClick={() => setPaused(p => !p)}
                className="ml-auto flex items-center gap-1 text-[9px] font-mono tracking-wider px-1.5 py-0.5 rounded border"
                style={paused
                  ? { color: '#D97706', borderColor: 'rgba(217,119,6,0.45)', background: 'rgba(217,119,6,0.10)' }
                  : { color: '#475569', borderColor: '#E2E8F0', background: '#F8FAFC' }}
                title={paused ? 'Resume following the newest events' : 'Stop jumping to the newest events'}>
          {paused ? <Play size={9} /> : <Pause size={9} />}
          {paused ? 'PAUSED' : 'LIVE'}
        </button>
      </div>
      <div ref={scroller} className="overflow-y-auto flex-1 min-h-0" style={{ scrollbarWidth: 'thin' }}>
        {rows.length === 0 ? (
          <div className="text-[10px] font-mono text-disabled text-center py-4 tracking-wider">
            {events.length === 0 ? 'AWAITING EVENTS' : 'NO EVENTS MATCH THE FILTER'}
          </div>
        ) : (
          <div className="flex flex-col">
            {shown.map(r => <EventRow key={r.key + r.firstTs} row={r} />)}
            {rows.length > shown.length && (
              <button type="button" onClick={() => setLimit(l => l + PAGE)}
                      className="text-[10px] font-mono text-muted hover:text-text py-1.5 tracking-wider">
                SHOW {Math.min(PAGE, rows.length - shown.length)} MORE ({rows.length - shown.length} hidden)
              </button>
            )}
          </div>
        )}
      </div>
    </div>
  );
}

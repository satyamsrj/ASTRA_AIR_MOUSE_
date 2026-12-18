import { memo } from 'react';
import { motion } from 'motion/react';
import { ArrowLeftRight, ChevronDown, ExternalLink, Video } from 'lucide-react';
import { API_BASE } from '@/services/apiBase';

interface CameraPipCardProps {
  swapped: boolean;
  collapsed: boolean;
  onToggleSwap: () => void;
  onToggleCollapse: () => void;
  children: React.ReactNode;
}

export const CameraPipCard = memo(function CameraPipCard({
  swapped,
  collapsed,
  onToggleSwap,
  onToggleCollapse,
  children,
}: CameraPipCardProps) {
  const handleDetach = () => {
    window.open(`${API_BASE}/api/camera/stream`, 'OffGridCameraPip', 'width=800,height=600');
  };

  if (collapsed) {
    return (
      <button
        type="button"
        onClick={onToggleCollapse}
        className="glass-panel rounded-lg px-3 py-1.5 flex items-center gap-2 text-[10px] font-mono font-semibold uppercase tracking-wider text-[#0F172A] hover:bg-[#EEF2F6] transition-colors"
      >
        <Video size={13} color="#0D9488" />
        <span>{swapped ? 'MINI MAP' : 'CAMERA PIP'}</span>
      </button>
    );
  }

  return (
    <motion.div
      layout
      initial={{ opacity: 0, y: 12 }}
      animate={{ opacity: 1, y: 0 }}
      transition={{ duration: 0.16 }}
      className="glass-panel rounded-xl overflow-hidden flex flex-col w-[308px] h-[196px]"
    >
      {/* Card Header Controls */}
      <div
        className="h-7 px-2.5 flex items-center justify-between border-b shrink-0"
        style={{ borderColor: '#E2E8F0', background: '#F8FAFC' }}
      >
        <div className="flex items-center gap-1.5 text-[9px] font-mono tracking-wider uppercase text-[#475569] font-semibold">
          <span className="w-1.5 h-1.5 rounded-full" style={{ background: '#0D9488' }} />
          <span>{swapped ? 'TACTICAL MAP' : 'FC CAMERA + YOLO'}</span>
        </div>

        <div className="flex items-center gap-1">
          <button
            type="button"
            onClick={onToggleSwap}
            title="Swap Camera <-> Map full-screen"
            className="w-5 h-5 rounded flex items-center justify-center text-[#475569] hover:text-[#0D9488] hover:bg-[#EEF2F6] transition-colors"
          >
            <ArrowLeftRight size={11} />
          </button>
          <button
            type="button"
            onClick={handleDetach}
            title="Detach MJPEG stream in separate window"
            className="w-5 h-5 rounded flex items-center justify-center text-[#475569] hover:text-[#0F172A] hover:bg-[#EEF2F6] transition-colors"
          >
            <ExternalLink size={11} />
          </button>
          <button
            type="button"
            onClick={onToggleCollapse}
            title="Minimize PiP"
            className="w-5 h-5 rounded flex items-center justify-center text-[#475569] hover:text-[#0F172A] hover:bg-[#EEF2F6] transition-colors"
          >
            <ChevronDown size={12} />
          </button>
        </div>
      </div>

      {/* Card Body */}
      <div className="flex-1 min-h-0 relative overflow-hidden">
        {children}
      </div>
    </motion.div>
  );
});

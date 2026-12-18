import { Routes, Route, Navigate } from 'react-router-dom';
import Cockpit from '@/pages/Cockpit';
import ModeSelection from '@/pages/ModeSelection';

export default function App() {
  return (
    <Routes>
      <Route path="/"           element={<Cockpit />} />
      <Route path="/simulation" element={<Cockpit initialSource="simulation" />} />
      <Route path="/hardware"   element={<Cockpit initialSource="hardware" />} />
      <Route path="/modes"      element={<ModeSelection />} />
      <Route path="*"           element={<Navigate to="/" replace />} />
    </Routes>
  );
}

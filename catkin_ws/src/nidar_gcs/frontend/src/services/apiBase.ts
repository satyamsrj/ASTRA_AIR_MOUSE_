// Backend base URLs. When the UI is served by the backend itself (http://<host>:8000) the
// backend is the page's own origin; under the Vite dev server (:5173) it is localhost:8000.
const devServer = typeof window !== 'undefined' && window.location.port === '5173';
export const API_BASE: string = import.meta.env.VITE_API_URL
  || (devServer || typeof window === 'undefined' ? 'http://localhost:8000' : window.location.origin);
export const WS_BASE: string = import.meta.env.VITE_WS_URL
  || API_BASE.replace(/^http/, 'ws') + '/api/ws';

const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('splashAPI', {
  onStatus: (cb) => {
    const handler = (_event, data) => cb(data);
    ipcRenderer.on('boot-status', handler);
    return () => ipcRenderer.removeListener('boot-status', handler);
  },
});

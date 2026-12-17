const { contextBridge } = require('electron');

contextBridge.exposeInMainWorld('nidarDesktop', {
  isDesktop: true,
  platform: process.platform,
  versions: {
    electron: process.versions.electron,
  },
});

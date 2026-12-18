const { app, BrowserWindow, Menu, dialog } = require('electron');
const { spawn, execFile } = require('child_process');
const fs = require('fs');
const http = require('http');
const net = require('net');
const path = require('path');

let mainWindow = null;
let splashWindow = null;
let backendProc = null;
let backendPort = null;
let isQuitting = false;
let backendExitedEarly = false;
let backendExitCode = null;
const stderrTail = [];
const MAX_STDERR_LINES = 20;
const MAX_LOG_BYTES = 5 * 1024 * 1024;

function sendSplashStatus(data) {
  if (!splashWindow || splashWindow.isDestroyed()) return;
  try {
    splashWindow.webContents.send('boot-status', data);
  } catch (_) {}
}

function closeSplashImmediate() {
  if (splashWindow && !splashWindow.isDestroyed()) {
    splashWindow.close();
  }
  splashWindow = null;
}

function createSplashWindow() {
  splashWindow = new BrowserWindow({
    width: 520,
    height: 320,
    frame: false,
    resizable: false,
    alwaysOnTop: true,
    center: true,
    show: true,
    backgroundColor: '#FFFFFF',
    title: 'OffGrid GCS — Starting',
    webPreferences: {
      preload: path.join(__dirname, 'splash-preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
    },
  });
  splashWindow.on('closed', () => {
    splashWindow = null;
  });
  return splashWindow.loadFile(path.join(__dirname, 'splash.html'));
}

function recordStderrLine(line) {
  stderrTail.push(line);
  if (stderrTail.length > MAX_STDERR_LINES) {
    stderrTail.shift();
  }
}

function createLogStream() {
  const logDir = path.join(app.getPath('userData'), 'logs');
  fs.mkdirSync(logDir, { recursive: true });
  const logFile = path.join(logDir, 'backend.log');
  try {
    if (fs.existsSync(logFile) && fs.statSync(logFile).size > MAX_LOG_BYTES) {
      const rotated = path.join(logDir, 'backend.log.1');
      if (fs.existsSync(rotated)) fs.unlinkSync(rotated);
      fs.renameSync(logFile, rotated);
    }
  } catch (err) {
    console.error('[desktop] Log rotation error:', err);
  }
  return fs.createWriteStream(logFile, { flags: 'a' });
}

function findFreePort() {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.unref();
    server.on('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const { port } = server.address();
      server.close((err) => (err ? reject(err) : resolve(port)));
    });
  });
}

function resolveBackendLaunch() {
  if (app.isPackaged) {
    const bundleDir = process.resourcesPath;
    const backendDir = path.join(bundleDir, 'backend');
    const frozenExe = path.join(
      backendDir,
      process.platform === 'win32' ? 'nidar-gcs-backend.exe' : 'nidar-gcs-backend'
    );
    if (fs.existsSync(frozenExe)) {
      return {
        cmd: frozenExe,
        args: [],
        cwd: backendDir,
        bundleDir,
        nidarRoot: process.env.NIDAR_ROOT || '',
      };
    }
    const venvPy = process.platform === 'win32'
      ? path.join(backendDir, '.venv', 'Scripts', 'python.exe')
      : path.join(backendDir, '.venv', 'bin', 'python');
    const pyCmd = fs.existsSync(venvPy) ? venvPy : (process.platform === 'win32' ? 'python' : 'python3');
    return {
      cmd: pyCmd,
      args: [path.join(backendDir, 'run.py')],
      cwd: backendDir,
      bundleDir,
      nidarRoot: process.env.NIDAR_ROOT || '',
    };
  }

  const gcsDir = path.resolve(__dirname, '..');
  const backendDir = path.join(gcsDir, 'backend');
  const venvPy = process.platform === 'win32'
    ? path.join(backendDir, '.venv', 'Scripts', 'python.exe')
    : path.join(backendDir, '.venv', 'bin', 'python');
  const pyCmd = fs.existsSync(venvPy) ? venvPy : (process.platform === 'win32' ? 'python' : 'python3');
  const candidateRoot = path.resolve(gcsDir, '..');
  const hasRepoSim = fs.existsSync(path.join(candidateRoot, 'scripts', 'test_takeoff.sh'));

  return {
    cmd: pyCmd,
    args: [path.join(backendDir, 'run.py')],
    cwd: backendDir,
    bundleDir: gcsDir,
    nidarRoot: process.env.NIDAR_ROOT || (hasRepoSim ? candidateRoot : ''),
  };
}

function startBackend(port) {
  const launch = resolveBackendLaunch();
  const logStream = createLogStream();
  const env = {
    ...process.env,
    GCS_HOST: '127.0.0.1',
    GCS_PORT: String(port),
    NIDAR_GCS_BUNDLE_DIR: launch.bundleDir,
    PYTHONUNBUFFERED: '1',
  };
  if (launch.nidarRoot) {
    env.NIDAR_ROOT = launch.nidarRoot;
  }

  backendExitedEarly = false;
  backendExitCode = null;
  backendProc = spawn(launch.cmd, launch.args, {
    cwd: launch.cwd,
    env,
    stdio: ['ignore', 'pipe', 'pipe'],
  });

  backendProc.stdout.on('data', (chunk) => {
    logStream.write(chunk);
    if (!app.isPackaged) process.stdout.write(chunk);
  });

  let stderrBuf = '';
  backendProc.stderr.on('data', (chunk) => {
    logStream.write(chunk);
    if (!app.isPackaged) process.stderr.write(chunk);
    stderrBuf += chunk.toString('utf8');
    const lines = stderrBuf.split(/\r?\n/);
    stderrBuf = lines.pop() || '';
    for (const line of lines) {
      if (line.trim()) recordStderrLine(line);
    }
  });

  backendProc.on('exit', (code) => {
    if (stderrBuf.trim()) recordStderrLine(stderrBuf.trim());
    logStream.end();
    backendExitedEarly = !isQuitting;
    backendExitCode = code;
    backendProc = null;
  });
}

function checkHealth(port) {
  return new Promise((resolve) => {
    const req = http.get(`http://127.0.0.1:${port}/api/health`, { timeout: 1000 }, (res) => {
      res.resume();
      resolve(res.statusCode === 200);
    });
    req.on('error', () => resolve(false));
    req.on('timeout', () => {
      req.destroy();
      resolve(false);
    });
  });
}

async function waitForBackend(port, timeoutMs = 15000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (backendExitedEarly) {
      throw new Error(`Backend process exited early with code ${backendExitCode}`);
    }
    if (await checkHealth(port)) {
      return;
    }
    await new Promise((r) => setTimeout(r, 200));
  }
  throw new Error(`Timed out after ${timeoutMs} ms waiting for backend /api/health on port ${port}`);
}

function stopBackend() {
  return new Promise((resolve) => {
    const proc = backendProc;
    if (!proc || proc.killed || proc.exitCode !== null) {
      resolve();
      return;
    }
    const pid = proc.pid;
    let settled = false;
    const finish = () => {
      if (!settled) {
        settled = true;
        backendProc = null;
        resolve();
      }
    };

    proc.once('exit', finish);

    if (process.platform === 'win32') {
      execFile('taskkill', ['/pid', String(pid), '/T', '/F'], () => finish());
      setTimeout(finish, 4000);
    } else {
      try {
        proc.kill('SIGTERM');
      } catch (_) {
        finish();
        return;
      }
      setTimeout(() => {
        if (!settled && proc.exitCode === null) {
          try {
            proc.kill('SIGKILL');
          } catch (_) {}
        }
        setTimeout(finish, 500);
      }, 4000);
    }
  });
}

function createWindow(port) {
  mainWindow = new BrowserWindow({
    width: 1440,
    height: 900,
    minWidth: 1024,
    minHeight: 700,
    show: false,
    backgroundColor: '#F4F6F8',
    titleBarStyle: 'hidden',
    titleBarOverlay: {
      color: '#FFFFFF',
      symbolColor: '#0F172A',
      height: 44,
    },
    title: 'OffGrid GCS',
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
    },
  });

  mainWindow.webContents.on('before-input-event', (event, input) => {
    if (input.type === 'keyDown' && input.control && input.shift && input.key.toUpperCase() === 'I') {
      event.preventDefault();
      mainWindow?.webContents.toggleDevTools();
    }
  });

  const readyPromise = new Promise((resolve) => {
    mainWindow.once('ready-to-show', resolve);
  });

  mainWindow.webContents.once('did-finish-load', async () => {
    if (!mainWindow) return;
    const autoCloseMs = Number(process.env.NIDAR_DESKTOP_AUTOCLOSE_MS || 0);
    if (autoCloseMs > 0) {
      try {
        const info = await mainWindow.webContents.executeJavaScript(`({
          origin: window.location.origin,
          pathname: window.location.pathname,
          isDesktop: Boolean(window.nidarDesktop && window.nidarDesktop.isDesktop),
          rootHtmlLen: (document.getElementById('root')?.innerHTML || '').length,
          canvasCount: document.querySelectorAll('canvas').length,
          cameraImgs: Array.from(document.querySelectorAll('img')).map(i => i.getAttribute('src')),
          title: document.title,
        })`);
        console.log('[desktop-smoke]', JSON.stringify(info));
      } catch (e) {
        console.error('[desktop-smoke] JS eval failed:', e);
      }
      setTimeout(() => app.quit(), autoCloseMs);
    }
  });

  mainWindow.on('closed', () => {
    mainWindow = null;
  });

  const initialPath = process.env.NIDAR_DESKTOP_INITIAL_PATH || '';
  mainWindow.loadURL(`http://127.0.0.1:${port}${initialPath}`);
  return readyPromise;
}

app.whenReady().then(async () => {
  Menu.setApplicationMenu(null);

  try {
    await createSplashWindow();
    const minSplash = new Promise((resolve) => setTimeout(resolve, 1800));

    sendSplashStatus({ step: 1, progress: 22, text: 'Binding loopback port...' });
    backendPort = await findFreePort();

    sendSplashStatus({
      step: 2,
      progress: 48,
      detail: `127.0.0.1:${backendPort}`,
      text: 'Starting FastAPI telemetry core...',
    });
    startBackend(backendPort);

    sendSplashStatus({ step: 3, progress: 74, text: 'Waiting for /api/health...' });
    await Promise.all([waitForBackend(backendPort, 15000), minSplash]);

    sendSplashStatus({
      step: 4,
      progress: 96,
      detail: 'READY',
      text: 'Initializing OccupancyGridMap & MJPEG...',
    });
    await createWindow(backendPort);
    sendSplashStatus({ step: 4, progress: 100, done: true, detail: 'ONLINE' });
    sendSplashStatus({ fadeOut: true });
    await new Promise((r) => setTimeout(r, 220));

    closeSplashImmediate();
    if (mainWindow && !mainWindow.isDestroyed()) {
      mainWindow.show();
    }
  } catch (err) {
    closeSplashImmediate();
    const tail = stderrTail.length ? `\n\nLast backend stderr:\n${stderrTail.join('\n')}` : '';
    dialog.showErrorBox('OffGrid GCS — Startup Error', `${err.message}${tail}`);
    isQuitting = true;
    await stopBackend();
    app.quit();
  }
});

app.on('window-all-closed', () => {
  app.quit();
});

app.on('before-quit', async (event) => {
  if (isQuitting) return;
  isQuitting = true;
  if (backendProc) {
    event.preventDefault();
    await stopBackend();
    app.exit(0);
  }
});

const fs = require('fs');
const path = require('path');
const { execSync } = require('child_process');

const frontendDir = path.resolve(__dirname, '../../frontend');
const distIndex = path.join(frontendDir, 'dist', 'index.html');

if (!fs.existsSync(distIndex)) {
  console.log('[desktop] frontend/dist missing — building frontend...');
  const nodeModules = path.join(frontendDir, 'node_modules');
  const npmCmd = process.platform === 'win32' ? 'npm.cmd' : 'npm';
  if (!fs.existsSync(nodeModules)) {
    execSync(`${npmCmd} ci --no-audit --no-fund`, { cwd: frontendDir, stdio: 'inherit' });
  }
  execSync(`${npmCmd} run build`, { cwd: frontendDir, stdio: 'inherit' });
} else {
  console.log('[desktop] Using existing frontend/dist.');
}

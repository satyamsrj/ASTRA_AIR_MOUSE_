const fs = require('fs');
const path = require('path');

const distIndex = path.resolve(__dirname, '../../frontend/dist/index.html');
if (!fs.existsSync(distIndex)) {
  console.error(`[desktop] Missing built UI at ${distIndex}. Rebuild catkin_ws/src/nidar_gcs/frontend first.`);
  process.exit(1);
}
console.log('[desktop] Using standalone frontend/dist.');

// Gate G7 — Headless Node verification of HTML workbench JS syntax, wrist_roll wiring,
// sled_yaw sign fix, pinch_tcp offset, and zero fake max_penetration_mm dock error!
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';

const htmlPath = path.resolve('workbench/staride_so101_workbench.html');
const html = fs.readFileSync(htmlPath, 'utf-8');
const m = html.match(/<script type="module">([\s\S]*?)<\/script>/);
if (!m) throw new Error('Missing <script type="module"> in workbench HTML');
const js = m[1];

// 1. Exact JS syntax check via node --check
const tmp = path.join(os.tmpdir(), 'staride_wb_g7_check.mjs');
fs.writeFileSync(tmp, js, 'utf-8');
execFileSync('node', ['--check', tmp], { stdio: 'inherit' });

// 2. Assert P0 fixes are present (NOT regressed!)
const assertions = [
  ['wrist_roll actuation in updateSledTransforms', js.includes('setJointZ(glbJointGroups.roll, sim.qRoll)')],
  ['qRoll initialized to -PI/2', js.includes('qRoll: -Math.PI / 2')],
  ['sled_yaw sign fix (panWorld + useYaw)', js.includes('panWorld + useYaw')],
  ['glbTcpMarker aligned to pinch_tcp (0,0,-0.089)', js.includes('glbTcpMarker.position.set(0.0, 0.0, -0.089)')],
  ['staride_replay_v2 Stage 1/2/3 loader', js.includes('staride_replay_v2_stage')],
  ['no Math.random() inside dock error', !js.includes('0.6 + Math.random()*0.9')],
  ['no max_penetration_mm masquerading as dock error', !js.includes('replay.data.summary.max_penetration_mm : 0.55')],
  ['Stage 3 Dual Float button present', html.includes('data-rstage="3"')],
  ['live PadFz / GJM / AprilTag HUD present', html.includes('id="hud-padfz"') && html.includes('id="hud-gjm"') && html.includes('id="hud-tagerr"')],
];

let failed = 0;
for (const [label, ok] of assertions) {
  console.log(`[${ok ? 'PASS' : 'FAIL'}] ${label}`);
  if (!ok) failed++;
}
if (failed > 0) process.exit(1);
console.log('ALL G7 HTML PARITY ASSERTIONS PASSED (9/9)');

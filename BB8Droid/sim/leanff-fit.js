// Fits the pendulum lean of BB-8 (sim.js, FF off) to lean = c + ka*a + kv*v from steady phases.
// Run: node leanff-fit.js, or ./check-jsc.sh leanff-fit.js
const {BB8Sim} = require('./sim.js');
const rows = [];
function run(accel, target) {
  const s = new BB8Sim({driveAccelLimit: accel, driveDecelLimit: accel, driveSpeedMax: 2000});
  s.advance(1);
  let prevV = 0, tChange = 0, lastA = 0;
  const T = 1 + target / accel + 3;   // s: settle, ramp, cruise
  for (let t = 0; t < T; t += 0.01) {
    s.input.vel = target / 2000;
    s.advance(0.01);
    const v = s.velRamped, a = (v - prevV) / 0.01 / 1000; prevV = v;
    if (Math.abs(a - lastA) > 0.05) tChange = t; lastA = a;
    if (t - tChange > 0.8) rows.push([1, a, v / 1000, s.pitchDeg()]);
  }
}
for (const A of [300, 500, 800, 1200]) for (const V of [500, 1000, 1500]) run(A, V);
// least squares (normal equations, 3x3)
const n = 3, M = [[0,0,0],[0,0,0],[0,0,0]], b = [0,0,0];
for (const r of rows) for (let i = 0; i < n; i++) { b[i] += r[i] * r[3]; for (let j = 0; j < n; j++) M[i][j] += r[i] * r[j]; }
for (let i = 0; i < n; i++) { let p = i; for (let k = i+1; k < n; k++) if (Math.abs(M[k][i]) > Math.abs(M[p][i])) p = k;
  [M[i], M[p]] = [M[p], M[i]]; [b[i], b[p]] = [b[p], b[i]];
  for (let k = i+1; k < n; k++) { const f = M[k][i] / M[i][i]; for (let j = i; j < n; j++) M[k][j] -= f * M[i][j]; b[k] -= f * b[i]; } }
const x = [0,0,0]; for (let i = n-1; i >= 0; i--) { let s = b[i]; for (let j = i+1; j < n; j++) s -= M[i][j] * x[j]; x[i] = s / M[i][i]; }
let res = 0; for (const r of rows) { const e = r[3] - (x[0] + x[1]*r[1] + x[2]*r[2]); res += e*e; }
console.log(`samples ${rows.length}: lean = ${x[0].toFixed(2)} + ${x[1].toFixed(2)}*a[m/s^2] + ${x[2].toFixed(2)}*v[m/s] deg, rms ${Math.sqrt(res/rows.length).toFixed(2)} deg`);

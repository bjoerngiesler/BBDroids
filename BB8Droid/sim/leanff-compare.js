// Fair comparison: each variant over a grid of ramps; reports achieved speed, start/stop times, head and shear.
// Run: node leanff-compare.js, or ./check-jsc.sh leanff-compare.js
const {BB8Sim, R2D} = require('./sim.js');
const KA = 11.0, KV = 5.7;
function run(o, stick) {
  const s = new BB8Sim({driveSpeedMax: 2000, ...o});
  const target = stick * 2;
  const r = {vc: 0, t80: null, headBack: 0, brkFwd: 0, headMax: 0, stop: null, dist: 0, shear: 0, pend: 0};
  let x0 = 0;
  for (let i = 0; i < 1100; i++) {
    const t = i * 0.01; s.input.vel = (t > 0.5 && t < 5.5) ? stick : 0; s.advance(0.01);
    const h = s.pq[2] * R2D, v = s.pqd[0];
    r.shear = Math.max(r.shear, s.shearUse || 0); r.headMax = Math.max(r.headMax, Math.abs(h)); r.pend = Math.max(r.pend, Math.abs(s.pitchDeg()));
    if (t < 5.5) { r.headBack = Math.max(r.headBack, -h); if (r.t80 === null && v >= 0.8 * target) r.t80 = t - 0.5; if (t > 5.0) r.vc = v; x0 = s.pq[0]; }
    else { r.brkFwd = Math.max(r.brkFwd, h); if (r.stop === null && Math.abs(v) < 0.05) { r.stop = t - 5.5; r.dist = s.pq[0] - x0; } }
  }
  return r;
}
const f = (x, d = 1) => (x === null || x === undefined) ? '  -' : x.toFixed(d);
const variants = [['today', () => ({})], ['FF speed only', () => ({balFFSpeed: KV})], ['FF full', () => ({balFFAccel: KA, balFFSpeed: KV})],
                  ['FF full + jerk', a => ({balFFAccel: KA, balFFSpeed: KV, driveJerk: 4 * a})], ['FF speed + jerk', a => ({balFFSpeed: KV, driveJerk: 4 * a})]];
for (const stick of [0.5, 1.0]) {
  console.log(`=== stick ${stick} (setpoint ${stick * 2} m/s) ===`);
  console.log('variant           accel decel | cruise  t80%  head back | brake head fwd  stop   dist | head max  pend  shear');
  for (const [n, fn] of variants) for (const a of [600, 900, 1200, 1800]) for (const d of [1500, 3000]) {
    const r = run({driveAccelLimit: a, driveDecelLimit: d, ...fn(a)}, stick);
    console.log(`${n.padEnd(17)} ${String(a).padStart(5)} ${String(d).padStart(5)} | ${f(r.vc, 2).padStart(5)} ${f(r.t80, 2).padStart(5)}s ${f(r.headBack).padStart(6)}    | ${f(r.brkFwd).padStart(11)}  ${f(r.stop, 2).padStart(5)}s ${f(r.dist, 2).padStart(5)}m | ${f(r.headMax).padStart(6)} ${f(r.pend).padStart(6)} ${f(r.shear * 100, 0).padStart(5)}%`);
  }
  console.log('');
}

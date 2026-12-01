// Runs the scripted inputs of test/scenario.h through the browser simulation's core (dosim.js) and prints the
// state every 0.1 s as CSV -- the reference for the C++ port (make check compares test/expected.csv with it).
//   jsc reference/scenario.js        (macOS: /System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc)
//   node reference/scenario.js
// Keep the steps in step with test/scenario.h.
const out = typeof print === 'function' ? print : console.log;
// "course" as the last argument: 25 s straight ahead at full speed over the obstacle course (reference/course.js)
let DO, COURSE;
const withCourse = (typeof process !== 'undefined' ? process.argv : arguments).indexOf('course') >= 0;
if (typeof require === 'function') { DO = require('./dosim.js'); COURSE = require('./course.js'); }
else { load(arguments.length > 0 ? arguments[0] : 'reference/dosim.js'); load((arguments.length > 0 ? arguments[0].replace('dosim.js', '') : 'reference/') + 'course.js'); DO = globalThis.DO; COURSE = globalThis.BB8COURSE; }

// [from t, vel, rot, lean, headP, headH, headR, driveOn]
const STEPS = [
  [0.0, 0, 0, 0, 0, 0, 0, 1],
  [1.0, 1, 0, 0, 0, 0, 0, 1],
  [3.0, 0, 0, 0, 0, 0, 0, 1],      // idle: AUTO_POS after 0.5 s
  [4.5, 0.5, 0.6, 0, 0, 0, 0, 1],  // drive a curve
  [6.0, 0, 0, 0.5, 0, 0, 0, 1],    // neck lean
  [7.0, -0.7, -0.3, 0, 20, 30, 10, 1], // backwards, head moves
  [8.5, 0, 0, 0, 0, 0, 0, 0],      // drive off
  [9.0, 0.3, 0, 0, 0, 0, 0, 1],    // on again
];
const sim = new DO.DOSim();
let course = null;
if (withCourse) {
  course = COURSE.makeCourse({lanes: [0]});
  sim.terrain = course;
  STEPS.length = 0;
  STEPS.push([0.0, 0, 0, 0, 0, 0, 0, 1], [0.5, 1, 0, 0, 0, 0, 0, 1]);
}
const N = withCourse ? 250 : 100;
const f = (v, n) => (Math.abs(v) < 1e-12 ? 0 : v).toFixed(n);
out('t,x,th,phi,xd,psi,wX,wZ,pwmL,pwmR,mode,neckGoal,headPitch,headHeading');
let step = 0;
for (let i = 0; i <= N; i++) {
  const t = i * 0.1;
  while (step + 1 < STEPS.length && STEPS[step + 1][0] <= t + 1e-9) step++;
  const s = STEPS[step];
  if (i > 0) {
    if (course) for (let k = 0; k < 10; k++) { sim.advance(0.01); course.update(0.01, [{x: sim.wX, z: sim.wZ, m: sim.p.mw + sim.p.mc + sim.p.mHead}]); }
    else sim.advance(0.1);
  }
  out([f(sim.t, 3), f(sim.q[0], 6), f(sim.q[1], 6), f(sim.q[2], 6), f(sim.qd[0], 6), f(sim.psi, 6), f(sim.wX, 6), f(sim.wZ, 6),
       f(sim.pwmL, 3), f(sim.pwmR, 3), sim.mode, f(sim.neckGoal, 4), f(sim.headPitch, 4), f(sim.headHeading, 4)].join(','));
  // inputs for the next interval
  const n = STEPS[step + 1 < STEPS.length && STEPS[step + 1][0] <= t + 0.1 + 1e-9 ? step + 1 : step];
  Object.assign(sim.input, {vel: n[1], rot: n[2], lean: n[3], headP: n[4], headH: n[5], headR: n[6], driveOn: !!n[7]});
}

// Runs the scripted inputs of test/bb8sim_check.cpp through the browser simulation's BB-8 core (bb8sim.js, a copy
// of BBDroids Arduino/BB8Droid/sim/sim.js) and prints the state every 0.1 s as CSV -- the reference for the C++
// port (make check compares test/expected_bb8*.csv with it).
//   jsc reference/bb8_scenario.js -- reference/bb8sim.js [autopos|course]
//   node reference/bb8_scenario.js [autopos|course]
// Keep the steps in step with test/bb8sim_check.cpp.
const out = typeof print === 'function' ? print : console.log;
const args = typeof process !== 'undefined' ? process.argv : arguments;
const variant = args.indexOf('course') >= 0 ? 'course' : args.indexOf('autopos') >= 0 ? 'autopos' : 'flat';
let BB8, COURSE;
if (typeof require === 'function') { BB8 = require('./bb8sim.js'); COURSE = require('./course.js'); }
else { load(arguments[0]); load(arguments[0].replace('bb8sim.js', 'course.js')); BB8 = globalThis.BB8; COURSE = globalThis.BB8COURSE; }

// [from t, vel, roll, headP, headR, headHeld, driveOn]
let STEPS = [
  [0.0, 0, 0, 0, 0, 1, 1],
  [1.0, 1, 0, 0, 0, 1, 1],        // full speed
  [3.0, 0, 0, 0, 0, 1, 1],        // brake
  [4.5, 0.5, 0.5, 0, 0, 1, 1],    // a curve
  [6.0, 0, 0, 30, 15, 1, 1],      // stop, head forward and to the side
  [7.0, -0.5, 0, 30, 15, 0, 1],   // backwards, head released: anneals
  [8.5, 0, 0, 0, 0, 1, 0],        // drive off
  [9.0, 0.3, -0.4, 0, 0, 1, 1],   // on again
];
// autopos: auto position, ZVD shaper on the roll goal, I bleed, dome shear limiter, a 3 % incline
const PARAMS = variant === 'autopos' ? {driveMode: 'autopos', rollShaper: 2, rollShaperT: 2.3, domeWorldMax: 10, inclineX: 3, rollKpReturn: 1.2} : {};
const sim = new BB8.BB8Sim(PARAMS);
let course = null, N = 100;
if (variant === 'course') {
  course = COURSE.makeCourse({lanes: [0]});
  sim.terrain = course;
  STEPS = [[0.0, 0, 0, 0, 0, 1, 1], [0.5, 0.5, 0, 0, 0, 1, 1]];
  N = 250;
}
const f = (v, n) => (Math.abs(v) < 1e-12 ? 0 : v).toFixed(n);
out('t,px,pth,pal,pxd,ry,rchi,rzeta,psi,wX,wZ,pwm,tilt,rollServo,domeP,domeR,state,rollLoad');
const STATES = {off: 0, vel: 1, autopos: 2, pos: 3};
let step = 0;
for (let i = 0; i <= N; i++) {
  const t = i * 0.1;
  while (step + 1 < STEPS.length && STEPS[step + 1][0] <= t + 1e-9) step++;
  if (i > 0) {
    if (course) for (let k = 0; k < 10; k++) { sim.advance(0.01); course.update(0.01, [{x: sim.wX, z: sim.wZ, m: sim.p.ms + sim.p.mp + sim.p.mh}]); }
    else sim.advance(0.1);
  }
  out([f(sim.t, 3), f(sim.pq[0], 6), f(sim.pq[1], 6), f(sim.pq[2], 6), f(sim.pqd[0], 6), f(sim.rq[0], 6), f(sim.rq[1], 6), f(sim.rq[2], 6),
       f(sim.psi, 6), f(sim.wX, 6), f(sim.wZ, 6), f(sim.pwm, 3), f(sim.tilt, 4), f(sim.rollServo.pos, 4), f(sim.domePServo.pos, 4),
       f(sim.domeRServo.pos, 4), STATES[sim.driveState], f(sim.rollLoad, 5)].join(','));
  // inputs for the next interval
  const n = STEPS[step + 1 < STEPS.length && STEPS[step + 1][0] <= t + 0.1 + 1e-9 ? step + 1 : step];
  Object.assign(sim.input, {vel: n[1], roll: n[2], headP: n[3], headR: n[4], headHeld: !!n[5], driveOn: !!n[6]});
}

// physics.test.mjs — plain Node, no dependencies.  node physics.test.mjs   (exits non-zero on any failure)
import * as PH from './physics.js';
const { DIM, PARAMS, decelFor, createWorld, trajectory, solveDraw, solveRunning, paceForWeight, _internal } = PH;

let pass = 0, fail = 0;
function check(name, ok, detail = '') {
  if (ok) { pass++; console.log(`PASS  ${name}${detail ? '  ' + detail : ''}`); }
  else { fail++; console.log(`FAIL  ${name}${detail ? '  ' + detail : ''}`); }
}
const deg = (r) => r * 180 / Math.PI;
const H = PARAMS.SUBSTEP;
function mulberry32(a) {
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const KE = (w) => w.bodies.reduce((s, b) => s + 0.5 * b.m * (b.vx * b.vx + b.vy * b.vy) + 0.5 * b.ki * b.m * (b.ux * b.ux + b.uy * b.uy), 0);
const bodyById = (w, id) => w.bodies.find((b) => b.id === id);
const GEOM = { L: 37, W: 5, matY: 2 };

// ------------------------------------------------------------------------------------------------ calibration table
console.log('\nCALIBRATION (default modern mid-bias bowl, bias -1 forehand, mat at y = 2, jack on the centre line)');
console.log(`K = ${PARAMS.K_BIAS.toFixed(4)} m/s^2 (CG offset ${PARAMS.BIAS_OFFSET * 1000} mm), bowl ${DIM.BOWL_M} kg ${DIM.BOWL_R * 2000} mm, jack ${DIM.JACK_M} kg ${DIM.JACK_R * 2000} mm`);
console.log('green  jack   decel   v0 m/s  km/h   time s  aim deg  Judson*0.82  wide@jack  bank-off  shoulder off @ dist (frac)  final turn');
for (const T of [12, 14, 16]) {
  for (const D of [23, 27, 32]) {
    const from = { x: 0, y: 2 }, target = { x: 0, y: 2 + D };
    const s = solveDraw({ from, target, bias: -1, greenSpeed: T, geom: { L: 40 } });
    const tr = trajectory({ x: 0, y: 2, aim: s.aim, speed: s.speed, bias: -1, greenSpeed: T, geom: { L: 40 } });
    const a = decelFor(T);
    const judson = deg(Math.atan(0.82 * 0.05 / (54 / (T * T))));
    const wideAtJack = D * Math.tan(s.aim), bankOff = (37 - 2) * Math.tan(s.aim);
    const sh = tr.widest, shDist = sh.y - 2;
    console.log(`${String(T).padStart(4)} s ${String(D).padStart(4)} m  ${a.toFixed(4)}  ${s.speed.toFixed(3)}  ${(s.speed * 3.6).toFixed(1).padStart(5)}  ${s.time.toFixed(2).padStart(6)}  ${deg(s.aim).toFixed(2).padStart(6)}  ${judson.toFixed(2).padStart(8)}  ${wideAtJack.toFixed(2).padStart(8)} m  ${bankOff.toFixed(2).padStart(6)} m  ${sh.off.toFixed(2).padStart(5)} m @ ${shDist.toFixed(1)} m (${(shDist / D).toFixed(2)})  ${deg(Math.abs(tr.end.heading - s.aim)).toFixed(0)} deg`);
  }
}
console.log('(bank-off = where the aiming line meets the front ditch, 35 m from the mat, measured from the centre line)');
console.log('\nNAMED SHOTS, 27 m jack, 14 s green (aim = degrees outside the mat-jack line)');
{
  const from = { x: 0, y: 2 }, target = { x: 0, y: 29 };
  for (const T of [12, 14, 16]) {
    const rows = [
      ['dead draw', solveDraw({ from, target, bias: -1, greenSpeed: T })],
      ['yard on (+1 m)', solveDraw({ from, target, bias: -1, through: 1, greenSpeed: T })],
      ['positive (+2 m)', solveDraw({ from, target, bias: -1, through: 2, greenSpeed: T })],
      ['swinger (w 0.75)', solveRunning({ from, target, bias: -1, weight: 0.75, greenSpeed: T })],
      ['drive (w 1.0)', solveRunning({ from, target, bias: -1, weight: 1, greenSpeed: T })],
    ];
    for (const [n, s] of rows) {
      const vt = s.speedAtTarget != null ? s.speedAtTarget : Math.sqrt(2 * decelFor(T) * (n.includes('+1') ? 1 : n.includes('+2') ? 2 : 0));
      console.log(`  ${T} s  ${n.padEnd(17)} aim ${deg(s.aim).toFixed(2).padStart(5)} deg  delivery ${s.speed.toFixed(2)} m/s (${(s.speed * 3.6).toFixed(1)} km/h)  at jack ${vt.toFixed(2)} m/s  green at jack ${(27 * Math.tan(s.aim)).toFixed(2)} m`);
    }
  }
}
console.log('');

// ------------------------------------------------------------------------------------------------ 1 green speed
{
  let worst = 0, worstD = 0;
  for (const T of [10, 11, 12, 13, 14, 15, 16, 17, 18]) {
    const s = solveDraw({ from: { x: 0, y: 2 }, target: { x: 0, y: 29 }, bias: -1, greenSpeed: T });
    worst = Math.max(worst, Math.abs(s.time - T));
    const w = createWorld({ greenSpeed: T });
    w.deliver({ id: 'b', x: 0, y: 2, aim: s.aim, speed: s.speed, bias: -1 });
    const r = w.settle();
    const b = bodyById(w, 'b');
    const stop = r.events.find((e) => e.type === 'stop');
    worst = Math.max(worst, Math.abs(stop.t - T));
    worstD = Math.max(worstD, Math.abs(Math.hypot(b.x, b.y - 2) - 27));
  }
  check('green speed: a bowl brought to rest 27 m from the mat takes exactly T seconds (10..18 s)', worst < 1e-6 && worstD < 1e-6,
    `max time error ${worst.toExponential(1)} s, max distance error ${worstD.toExponential(1)} m`);
  check('decelFor: faster green (more seconds) = less deceleration', decelFor(10) > decelFor(14) && decelFor(14) > decelFor(18));
}

// ------------------------------------------------------------------------------------------------ 2 solver accuracy
{
  let worstDraw = 0, worstRun = 0, nD = 0, nR = 0, worstSim = 0, nSim = 0;
  const geom = { L: 40, W: 5, matY: 2 };
  for (const T of [10, 12, 14, 16, 18]) {
    for (const matY of [2, 4, 8]) {
      for (const D of [21, 24, 27, 30, 33, 36]) {
        if (matY + D > 39) continue;
        for (const tx of [-2, -0.8, 0, 1.1, 2]) {
          for (const mx of [-0.3, 0, 0.25]) {
            for (const bias of [-1, 1]) {
              const from = { x: mx, y: matY }, target = { x: tx, y: matY + D };
              for (const through of [0, 1, 2]) {
                const s = solveDraw({ from, target, bias, through, greenSpeed: T, geom });
                const tr = trajectory({ x: mx, y: matY, aim: s.aim, speed: s.speed, bias, greenSpeed: T, geom, n: 0, ditch: false });
                const atT = trajectory({ x: mx, y: matY, aim: s.aim, speed: s.speed, bias, greenSpeed: T, geom, times: [s.timeAtTarget], ditch: false }).points[0];
                const e1 = Math.hypot(atT.x - tx, atT.y - target.y);
                const e2 = Math.hypot(tr.end.x - s.end.x, tr.end.y - s.end.y);
                const arcPast = 0.5 * (s.speed - decelFor(T) * s.timeAtTarget) ** 2 / decelFor(T);
                const e3 = Math.abs(arcPast - through);
                worstDraw = Math.max(worstDraw, e1, e2, e3); nD++;
                if (through === 0 && tx === 1.1 && mx === 0.25 && nSim < 60) {
                  const w = createWorld({ greenSpeed: T, L: 40, matY });
                  w.deliver({ id: 'b', x: mx, y: matY, aim: s.aim, speed: s.speed, bias });
                  w.settle();
                  const b = bodyById(w, 'b');
                  worstSim = Math.max(worstSim, Math.hypot(b.x - tx, b.y - target.y)); nSim++;
                }
              }
              for (const weight of [0.3, 0.5, 0.75, 0.9, 1]) {
                const s = solveRunning({ from, target, bias, weight, greenSpeed: T, geom });
                const p = trajectory({ x: mx, y: matY, aim: s.aim, speed: s.speed, bias, greenSpeed: T, geom, times: [s.time], ditch: false }).points[0];
                worstRun = Math.max(worstRun, Math.hypot(p.x - tx, p.y - target.y), Math.abs(p.v - s.speedAtTarget)); nR++;
              }
            }
          }
        }
      }
    }
  }
  check(`solveDraw: ${nD} draws (10-18 s, 21-36 m, mats x -0.3..0.25 y 2..8, targets x -2..2, both biases, through 0/1/2) pass through the target and stop 'through' m on`,
    worstDraw < 0.01, `worst error ${worstDraw.toExponential(2)} m`);
  check(`solveDraw: ${nSim} simulated in the world finish on target`, worstSim < 0.01, `worst ${worstSim.toExponential(2)} m`);
  check(`solveRunning: ${nR} running shots (weight 0.3..1) pass through the target at the stated pace`, worstRun < 0.01, `worst ${worstRun.toExponential(2)}`);
}

// ------------------------------------------------------------------------------------------------ 3 trajectory == stepped world
{
  let worst = 0, cases = 0;
  for (const [T, aim, speed, bias] of [[14, 0.14, 3.9, -1], [12, -0.1, 4.6, 1], [17, 0.25, 3.2, -1], [14, 0.01, 9.5, -1], [10, 0, 0.03, 1]]) {
    const w = createWorld({ greenSpeed: T });
    w.deliver({ id: 'b', x: 0.1, y: 2, aim, speed, bias });
    const times = [], pos = [];
    while (w.isMoving()) { w.step(H); const b = bodyById(w, 'b'); times.push(w.time); pos.push([b.x, b.y]); }
    const tr = trajectory({ x: 0.1, y: 2, aim, speed, bias, greenSpeed: T, geom: w.geom, times: times.map((t) => t) });
    for (let i = 0; i < times.length; i++) {
      const b = pos[i], p = tr.points[i];
      if (bodyById(w, 'b').inDitch && i === times.length - 1) continue;
      worst = Math.max(worst, Math.hypot(b[0] - p.x, b[1] - p.y));
    }
    const tr2 = trajectory({ x: 0.1, y: 2, aim, speed, bias, greenSpeed: T, geom: w.geom });
    const b = bodyById(w, 'b');
    worst = Math.max(worst, Math.hypot(b.x - tr2.end.x, b.y - tr2.end.y));
    cases++;
  }
  check(`trajectory() agrees with the stepped world for a lone bowl (${cases} runs incl. a drive into the ditch)`, worst < 1e-9, `max diff ${worst.toExponential(2)} m`);
}

// ------------------------------------------------------------------------------------------------ 4 named shots
{
  const from = { x: 0, y: 2 }, target = { x: 0, y: 29 };
  let ok = true; const lines = [];
  for (const T of [12, 14, 16]) {
    for (const bias of [-1, 1]) {
      const s0 = Math.abs(solveDraw({ from, target, bias, greenSpeed: T }).aim);
      const s1 = Math.abs(solveDraw({ from, target, bias, through: 1.5, greenSpeed: T }).aim);
      const s2 = Math.abs(solveRunning({ from, target, bias, weight: 0.75, greenSpeed: T }).aim);
      const s3 = Math.abs(solveRunning({ from, target, bias, weight: 1, greenSpeed: T }).aim);
      ok = ok && s0 > s1 && s1 > s2 && s2 > s3 && deg(s3) < 1 && s3 < s0 / 8 && deg(s2) > 0.8 && (s0 - s1) / s0 < 0.35;
      lines.push(`${T}s b${bias}: ${deg(s0).toFixed(2)} > ${deg(s1).toFixed(2)} > ${deg(s2).toFixed(2)} > ${deg(s3).toFixed(2)}`);
    }
  }
  check('named shots: dead draw widest > yard on (+1.5 m) tighter > swinger tighter again but still takes green > drive nearly straight (<1 deg, <1/8 of the draw)', ok, lines.join(' | '));
}

// ------------------------------------------------------------------------------------------------ 5 faster green takes more green
{
  const from = { x: 0, y: 2 }, target = { x: 0, y: 29 };
  const a = [10, 12, 14, 16, 18].map((T) => Math.abs(solveDraw({ from, target, bias: -1, greenSpeed: T }).aim));
  check('faster green takes more green', a.every((v, i) => i === 0 || v > a[i - 1]), a.map((v) => deg(v).toFixed(2)).join(' < '));
  // Judson: for a particular DELIVERY speed, the slower green means more time in course and more turn
  const r = [12, 14, 16].map((T) => {
    const pace = Math.sqrt(10 * 10 - 2 * decelFor(T) * 27);
    return Math.abs(solveRunning({ from, target, bias: -1, pace, greenSpeed: T }).aim);
  });
  check('a 10 m/s drive on a slower green needs MORE aim (longer time in course; Judson)', r[0] > r[1] && r[1] > r[2], r.map((v) => deg(v).toFixed(3)).join(' > '));
}

// ------------------------------------------------------------------------------------------------ 6 symmetry
{
  const a = trajectory({ x: 0.2, y: 2, aim: 0.15, speed: 3.9, bias: -1, greenSpeed: 15 });
  const b = trajectory({ x: -0.2, y: 2, aim: -0.15, speed: 3.9, bias: 1, greenSpeed: 15 });
  let worst = 0;
  for (let i = 0; i < a.points.length; i++) worst = Math.max(worst, Math.abs(a.points[i].x + b.points[i].x), Math.abs(a.points[i].y - b.points[i].y));
  const s1 = solveDraw({ from: { x: 0.3, y: 2 }, target: { x: 0.7, y: 28 }, bias: -1 });
  const s2 = solveDraw({ from: { x: -0.3, y: 2 }, target: { x: -0.7, y: 28 }, bias: 1 });
  check('symmetry: mirrored bias mirrors the path and the aim', worst < 1e-12 && Math.abs(s1.aim + s2.aim) < 1e-12 && Math.abs(s1.speed - s2.speed) < 1e-12, `path ${worst.toExponential(1)}`);
  check('bias -1 (forehand) is aimed right and curls left; widest point at ~63% of the run', s1.aim > Math.atan2(0.4, 26) && Math.abs((a.widest.y - 2) / (a.end.y - 2) - 0.63) < 0.03, `shoulder at ${((a.widest.y - 2) / (a.end.y - 2)).toFixed(3)}`);
}

// ------------------------------------------------------------------------------------------------ 7 impulse: momentum and energy
{
  const rng = mulberry32(7);
  let worstP = 0, worstE = -1;
  const mk = (kind) => ({ kind, m: kind === 'jack' ? DIM.JACK_M : DIM.BOWL_M, ki: kind === 'jack' ? 0.4 : 0.43, vx: 0, vy: 0 });
  for (let i = 0; i < 2000; i++) {
    const A = mk(rng() < 0.2 ? 'jack' : 'bowl'), B = mk(rng() < 0.3 ? 'jack' : 'bowl');
    A.vx = (rng() - 0.5) * 20; A.vy = (rng() - 0.5) * 20; B.vx = (rng() - 0.5) * 4; B.vy = (rng() - 0.5) * 4;
    const th = rng() * Math.PI * 2, nx = Math.cos(th), ny = Math.sin(th);
    const vn = (A.vx - B.vx) * nx + (A.vy - B.vy) * ny;
    if (vn <= 0) continue;
    const p0x = A.m * A.vx + B.m * B.vx, p0y = A.m * A.vy + B.m * B.vy;
    const e0 = 0.5 * A.m * (A.vx ** 2 + A.vy ** 2) + 0.5 * B.m * (B.vx ** 2 + B.vy ** 2);
    _internal.pairImpulse(A, B, nx, ny, vn);
    const p1x = A.m * A.vx + B.m * B.vx, p1y = A.m * A.vy + B.m * B.vy;
    const e1 = 0.5 * A.m * (A.vx ** 2 + A.vy ** 2) + 0.5 * B.m * (B.vx ** 2 + B.vy ** 2);
    worstP = Math.max(worstP, Math.hypot(p1x - p0x, p1y - p0y));
    worstE = Math.max(worstE, (e1 - e0) / e0);
  }
  check('impulse: linear momentum conserved exactly (2000 random impacts)', worstP < 1e-12, `max error ${worstP.toExponential(1)} kg m/s`);
  check('impulse: kinetic energy never increases', worstE <= 1e-12, `max relative change ${worstE.toExponential(2)}`);
  // through whole collision sequences in the world: total KE (translation + rolling spin) never increases
  let worstWorld = -1, sets = 0;
  for (let k = 0; k < 40; k++) {
    const r = mulberry32(100 + k);
    const w = createWorld({ greenSpeed: 14 });
    w.placeJack((r() - 0.5) * 0.4, 29);
    for (let j = 0; j < 5; j++) w.placeBowl({ id: 'p' + j, x: (r() - 0.5) * 0.8, y: 28.4 + j * 0.3, bias: -1 });
    w.bodies.forEach((b, i, arr) => { /* placed bodies may overlap: settle removes overlap without energy */ });
    const s = solveRunning({ from: { x: 0, y: 2 }, target: { x: (r() - 0.5) * 0.3, y: 28.5 }, bias: -1, weight: 0.6 + r() * 0.4 });
    w.deliver({ id: 'd', x: 0, y: 2, aim: s.aim, speed: s.speed, bias: -1 });
    let e = KE(w);
    while (w.isMoving()) { w.step(H); const e2 = KE(w); worstWorld = Math.max(worstWorld, (e2 - e) / Math.max(e, 1e-12)); e = e2; }
    sets++;
  }
  check(`world: total kinetic energy never increases through collisions, sliding and rolling (${sets} crowded heads)`, worstWorld <= 1e-9, `max step increase ${worstWorld.toExponential(2)}`);
}

// ------------------------------------------------------------------------------------------------ 8 bowl on jack, head on
{
  const A = { kind: 'bowl', m: DIM.BOWL_M, ki: 0.43, vx: 0, vy: 2 }, B = { kind: 'jack', m: DIM.JACK_M, ki: 0.4, vx: 0, vy: 0 };
  _internal.pairImpulse(A, B, 0, 1, 2);
  const ratio = B.vy / 2, expect = (1 + PARAMS.E_BOWL_JACK) * DIM.BOWL_M / (DIM.BOWL_M + DIM.JACK_M);
  check('bowl on jack head on: jack leaves at (1+e) M/(M+m) of the bowl speed', Math.abs(ratio - expect) < 1e-12 && ratio > 1.4, `ratio ${ratio.toFixed(4)} (bowl keeps ${(A.vy / 2).toFixed(3)})`);
  // in the world: jack then slides into rolling at 1/(1+k) of that
  const w = createWorld({ greenSpeed: 14 });
  w.placeJack(0, 20);
  w.deliver({ id: 'b', x: 0, y: 10, aim: 0, speed: 3.0, bias: 0 });
  const ev = w.settle().events;
  const hit = ev.find((e) => e.type === 'hit');
  const j = bodyById(w, 'jack');
  const vImpact = hit.speed, a = decelFor(14), vL = expect * vImpact, vR = vL / 1.4, mg = PARAMS.MU_SLIDE * PARAMS.G;
  const predicted = (vL * vL - vR * vR) / (2 * mg) + vR * vR / (2 * a);
  const run = j.y - (20);
  check('bowl on jack in the world: jack slides then rolls at (1+e)M/(M+m)/(1+k) x impact speed', Math.abs(run - predicted) / predicted < 0.01 && (hit.a === 'jack' || hit.b === 'jack'),
    `impact ${vImpact.toFixed(3)} m/s, jack rolls on ${run.toFixed(3)} m (predicted ${predicted.toFixed(3)}), rolling speed ratio ${(vR / vImpact).toFixed(3)}`);
}

// ------------------------------------------------------------------------------------------------ 9 equal masses head on, and Judson's measured fractions
{
  const A = { kind: 'bowl', m: DIM.BOWL_M, ki: 0.43, vx: 0, vy: 3 }, B = { kind: 'bowl', m: DIM.BOWL_M, ki: 0.43, vx: 0, vy: 0 };
  _internal.pairImpulse(A, B, 0, 1, 3);
  check('equal masses head on roughly swap (struck takes (1+e)/2, striker keeps (1-e)/2)', B.vy / 3 > 0.85 && A.vy / 3 < 0.15, `struck ${(B.vy / 3).toFixed(3)}, striker ${(A.vy / 3).toFixed(3)}`);
  const res = [];
  for (const off of [0, 0.05, 0.09]) {
    const w = createWorld({ greenSpeed: 14 });
    w.placeBowl({ id: 't', x: off, y: 25, bias: -1 });
    const v = 3.0, a = decelFor(14);
    w.deliver({ id: 's', x: 0, y: 15, aim: 0, speed: v, bias: 0 });
    // notional run: from the contact point
    const ev = w.settle().events;
    const h = ev.find((e) => e.type === 'hit');
    const yc = 25 - Math.sqrt((2 * DIM.BOWL_R) ** 2 - off * off);
    const vImp = Math.sqrt(v * v - 2 * a * (yc - 15));
    const notional = vImp * vImp / (2 * a);
    const t = bodyById(w, 't'), s = bodyById(w, 's');
    const wd = Math.hypot(t.x - off, t.y - 25), fd = Math.hypot(s.x - 0, s.y - yc);
    const wa = deg(Math.atan2(t.x - off, t.y - 25)), fa = deg(Math.atan2(s.x, s.y - yc));
    res.push({ off, wrest: wd / notional, follow: fd / notional, wa, fa, h: !!h });
  }
  console.log('   Judson (measured) vs model: offset 0 / 5 cm / 9 cm');
  for (const r of res) console.log(`     offset ${(r.off * 100).toFixed(0)} cm: struck ${(r.wrest * 100).toFixed(0)}% at ${r.wa.toFixed(0)} deg, striker follows ${(r.follow * 100).toFixed(0)}% at ${r.fa.toFixed(0)} deg`);
  console.log('     Judson: 0: 45-49% / 18-19%;  5 cm: 41-47% at 16-20 deg / 30-32% at 7-10 deg;  9 cm: 22-30% at 44-46 deg / 58-59% at 16-25 deg');
  check('full-face bowl on bowl: struck runs ~40% of notional run, striker follows through ~14% (Judson 45-49% / 18-19%)',
    res[0].wrest > 0.35 && res[0].wrest < 0.5 && res[0].follow > 0.1 && res[0].follow < 0.22);
  check('oblique hits: struck goes off wider and shorter, striker follows further (same trend as Judson)',
    res[2].wa > res[1].wa && res[1].wa > 5 && res[2].wrest < res[0].wrest && res[2].follow > res[0].follow);
}

// ------------------------------------------------------------------------------------------------ 10 plant through touching bowls
{
  const w = createWorld({ greenSpeed: 14 });
  const S = 2 * DIM.BOWL_R;
  w.placeBowl({ id: 'B', x: 0, y: 26, bias: -1 });
  w.placeBowl({ id: 'C', x: 0, y: 26 + S, bias: -1 });
  w.deliver({ id: 'A', x: 0, y: 16, aim: 0, speed: 3.0, bias: 0 });
  const ev = w.settle().events;
  const B = bodyById(w, 'B'), C = bodyById(w, 'C');
  const dB = Math.hypot(B.x, B.y - 26), dC = Math.hypot(C.x, C.y - 26 - S);
  const hitsBC = ev.filter((e) => e.type === 'hit' && ((e.a === 'B' && e.b === 'C') || (e.a === 'C' && e.b === 'B'))).length;
  check('plant: A struck into touching B transfers through to C (C goes, B barely moves)', dC > 1.0 && dB < 0.35 * dC && hitsBC >= 1, `B moved ${dB.toFixed(3)} m, C moved ${dC.toFixed(3)} m`);
}

// ------------------------------------------------------------------------------------------------ 11 no tunnelling
{
  let ok = true; const notes = [];
  for (const [kind, off] of [['jack', 0], ['bowl', 0], ['jack', DIM.BOWL_R + DIM.JACK_R - 0.002], ['bowl', 2 * DIM.BOWL_R - 0.002]]) {
    const w = createWorld({ greenSpeed: 14, L: 60 });
    if (kind === 'jack') w.placeJack(off, 20); else w.placeBowl({ id: 'T', x: off, y: 20, bias: -1 });
    w.deliver({ id: 'D', x: 0, y: 2, aim: 0, speed: 15, bias: 0 });
    const ev = w.settle().events;
    const tid = kind === 'jack' ? 'jack' : 'T';
    const hit = ev.some((e) => e.type === 'hit' && (e.a === tid || e.b === tid));
    const t = bodyById(w, tid);
    ok = ok && hit && Math.hypot(t.x - off, t.y - 20) > 0.05;
    notes.push(`${kind}${off ? ' 2mm-edge' : ''}: hit ${hit}, moved ${Math.hypot(t.x - off, t.y - 20).toFixed(2)} m`);
  }
  check('no tunnelling at 15 m/s (jack and bowl, full and 2 mm edge contacts)', ok, notes.join('; '));
}

// ------------------------------------------------------------------------------------------------ 12 crowded heads: overlap, rest, events
function randomEnd(seed, greenSpeed = 14, recordEvents = null, stepDt = 0) {
  const rng = mulberry32(seed);
  const w = createWorld({ greenSpeed, seed });
  const jx = (rng() - 0.5) * 1.0, jy = 27 + rng() * 6;
  w.placeJack(jx, jy);
  for (let i = 0; i < 16; i++) {
    const bias = rng() < 0.5 ? -1 : 1, team = i % 2;
    const from = { x: (rng() - 0.5) * 0.2, y: 2 };
    const target = { x: jx + (rng() - 0.5) * 0.9, y: jy + (rng() - 0.5) * 1.2 };
    let s;
    const r = rng();
    if (r < 0.65) s = solveDraw({ from, target, bias, through: rng() * 2, greenSpeed });
    else if (r < 0.9) s = solveRunning({ from, target, bias, weight: 0.4 + rng() * 0.45, greenSpeed });
    else s = solveRunning({ from, target: { x: jx, y: jy }, bias, weight: 0.9 + rng() * 0.1, greenSpeed });
    const err = 1 + (rng() - 0.5) * 0.06;
    w.deliver({ id: 'b' + i, team, owner: team, x: from.x, y: from.y, aim: s.aim + (rng() - 0.5) * 0.01, speed: s.speed * err, bias });
    let res;
    if (stepDt) { const ev = []; while (w.isMoving()) ev.push(...w.step(stepDt)); res = { events: ev }; }
    else res = w.settle();
    if (recordEvents) recordEvents(w, res.events, 'b' + i);
  }
  return w;
}
{
  let worstOverlap = 0, moving = 0, nan = 0, ends = 0, badOrder = 0, missingStop = 0, jackHitsNamed = true, hits = 0, ditch = 0, touchingPairs = 0;
  const t0 = performance.now();
  for (let seed = 1; seed <= 300; seed++) {
    const w = randomEnd(seed, [12, 14, 16][seed % 3], (w, events) => {
      let last = -Infinity;
      for (const e of events) { if (e.t < last - 1e-12) badOrder++; last = e.t; }
      const ended = new Set(events.filter((e) => e.type === 'stop' || e.type === 'ditch').map((e) => e.id));
      const movers = new Set();
      for (const e of events) { if (e.type === 'hit') { movers.add(e.a); movers.add(e.b); hits++; if (e.a !== 'jack' && e.b !== 'jack' && (bodyById(w, e.a)?.kind === 'jack' || bodyById(w, e.b)?.kind === 'jack')) jackHitsNamed = false; } }
      for (const id of movers) { const b = bodyById(w, id); if (b && !ended.has(id)) missingStop++; }
      ditch += events.filter((e) => e.type === 'ditch').length;
    });
    ends++;
    const bs = w.bodies;
    for (const b of bs) { if (b.moving) moving++; if (!Number.isFinite(b.x + b.y)) nan++; }
    for (let i = 0; i < bs.length; i++) for (let j = i + 1; j < bs.length; j++) {
      const a = bs[i], b = bs[j];
      if (a.inDitch !== b.inDitch || a.ditch !== b.ditch) continue;
      const gap = Math.hypot(a.x - b.x, a.y - b.y) - a.r - b.r;
      if (gap < 0.0005) touchingPairs++;
      worstOverlap = Math.max(worstOverlap, -gap);
    }
  }
  const ms = performance.now() - t0;
  check(`crowded heads: ${ends} seeded random 16-bowl ends, no overlap after settling`, worstOverlap < 1e-6, `worst overlap ${Math.max(0, worstOverlap).toExponential(2)} m; ${touchingPairs} touching pairs; ${hits} hits; ${ditch} ditched`);
  check('crowded heads: everything at rest, nothing NaN', moving === 0 && nan === 0);
  check('events: time-ordered within each delivery; every body that moves gets stop or ditch; jack hits name the jack', badOrder === 0 && missingStop === 0 && jackHitsNamed, `out-of-order ${badOrder}, missing stop ${missingStop}`);
  console.log(`   (300 ends x 16 deliveries simulated in ${(ms / 1000).toFixed(2)} s)`);
  // no jitter: a settled head does not move when stepped further
  const w = randomEnd(5);
  const before = JSON.stringify(w.bodies.map((b) => [b.x, b.y]));
  for (let i = 0; i < 120; i++) w.step(1 / 60);
  check('no residual jitter: a settled head is unchanged after 2 s more stepping', JSON.stringify(w.bodies.map((b) => [b.x, b.y])) === before && !w.isMoving());
}

// ------------------------------------------------------------------------------------------------ 13 ditch and side
{
  const w = createWorld({ greenSpeed: 14 });
  w.deliver({ id: 'd', x: 0.3, y: 2, aim: 0.02, speed: 6, bias: -1 });
  const tr = trajectory({ x: 0.3, y: 2, aim: 0.02, speed: 6, bias: -1, greenSpeed: 14, geom: w.geom });
  const ev = w.settle().events;
  const b = bodyById(w, 'd');
  const de = ev.find((e) => e.type === 'ditch');
  check('front ditch: crossing y = L drops in, at rest, flagged, event fired, x where it entered', !!de && de.end === 'front' && b.inDitch === true && b.ditch === 'front' && !b.moving && Math.abs(b.y - (37 + DIM.BOWL_R)) < 1e-12 && Math.abs(b.x - tr.end.x) < 1e-9 && tr.end.inDitch === true && tr.end.ditch === 'front',
    `x ${b.x.toFixed(4)}, trajectory end x ${tr.end.x.toFixed(4)}, t ${de && de.t.toFixed(3)} vs ${tr.end.t.toFixed(3)}`);
  // two bowls into the same spot never overlap in the ditch
  w.deliver({ id: 'e', x: 0.3, y: 2, aim: 0.02, speed: 6, bias: -1 });
  w.settle();
  const e2 = bodyById(w, 'e');
  check('ditched bodies never overlap each other', Math.hypot(e2.x - b.x, e2.y - b.y) >= 2 * DIM.BOWL_R - 1e-9 && e2.inDitch === true && e2.ditch === 'front');
  // rear ditch: knocked back toward the mat
  const w2 = createWorld({ greenSpeed: 14 });
  w2.placeBowl({ id: 'r', x: 0, y: 1.0, bias: -1 });
  w2.deliver({ id: 'k', x: 0, y: 3.0, aim: Math.PI, speed: 3, bias: 0 });
  const ev2 = w2.settle().events;
  check('rear ditch: a bowl knocked back past y = 0 drops into the rear ditch', bodyById(w2, 'r').ditch === 'rear' && ev2.some((e) => e.type === 'ditch' && e.end === 'rear'));
  // side
  const w3 = createWorld({ greenSpeed: 14 });
  w3.deliver({ id: 's', x: 0, y: 2, aim: 0.25, speed: 3.9, bias: 1 });
  const ev3 = w3.settle().events;
  const s3 = bodyById(w3, 's');
  check("side: 'side' fires when the centre crosses x = W/2 and 'out' is set when it rests wholly outside",
    ev3.some((e) => e.type === 'side' && e.id === 's') && s3.out === (Math.abs(s3.x) - DIM.BOWL_R > 2.5) && s3.out, `rests at x ${s3.x.toFixed(2)}`);
  const w4 = createWorld({ greenSpeed: 14 });
  w4.placeBowl({ id: 'h', x: 2.5 + DIM.BOWL_R - 0.01, y: 20, bias: -1 });
  w4.settle();
  check("side: a bowl resting across the boundary line is not 'out'", bodyById(w4, 'h').out === false);
  // place in ditch (for rulings)
  const w5 = createWorld({ greenSpeed: 14 });
  const pj = w5.placeJack(0.4, 30, { inDitch: true });
  const pb = w5.placeBowl({ id: 't', x: -0.2, y: 36.9, bias: -1, inDitch: true });
  check('placeJack/placeBowl with inDitch put the body at rest in the front ditch at its x', pj.inDitch === true && pj.ditch === 'front' && pj.y > 37 && pj.x === 0.4 && pb.inDitch === true && pb.ditch === 'front' && pb.y > 37 && pb.x === -0.2 && !pj.moving);
  // a green body near the ditch edge is not hit by ditched ones
  w5.deliver({ id: 'z', x: 0.4, y: 2, aim: 0, speed: Math.sqrt(2 * decelFor(14) * 34.9), bias: 0 });
  const ev5 = w5.settle().events;
  check('ditched bodies take no part in collisions on the green', !ev5.some((e) => e.type === 'hit'));
}

// ------------------------------------------------------------------------------------------------ 14 struck bowl behaviour
{
  // a resting bowl struck straight from behind curls toward its own bias side
  const res = [];
  for (const bias of [-1, 1]) {
    const w = createWorld({ greenSpeed: 14 });
    w.placeBowl({ id: 't', x: 0, y: 20, bias, heading: 0 });
    w.deliver({ id: 's', x: 0, y: 12, aim: 0, speed: 2.6, bias: 0 });
    w.settle();
    res.push(bodyById(w, 't').x);
  }
  check('struck bowl rolls on with its own bias (resting bowl knocked straight on curls to its bias side)', res[0] < -0.02 && res[1] > 0.02, `x ${res[0].toFixed(3)} / ${res[1].toFixed(3)}`);
  // a struck bowl lying across its line (turned 80 deg) curls much less than a clean bowl
  const w = createWorld({ greenSpeed: 14 });
  w.placeBowl({ id: 't', x: 0, y: 20, bias: -1, heading: 1.4 });
  w.deliver({ id: 's', x: 0, y: 12, aim: 0, speed: 2.6, bias: 0 });
  w.settle();
  const tx = bodyById(w, 't').x;
  check('struck bowl not on its running surface: reduced bias', Math.abs(tx) < Math.abs(res[0]), `x ${tx.toFixed(3)} vs aligned ${res[0].toFixed(3)}`);
  // wick: a light glancing contact deflects a little and bleeds little speed
  const w2 = createWorld({ greenSpeed: 14 });
  w2.placeBowl({ id: 't', x: 2 * DIM.BOWL_R - 0.006, y: 20, bias: -1 });
  w2.deliver({ id: 's', x: 0, y: 2, aim: 0, speed: 4, bias: 0 });
  const free = trajectory({ x: 0, y: 2, aim: 0, speed: 4, bias: 0, greenSpeed: 14, n: 0 });
  w2.settle();
  const s = bodyById(w2, 's'), t = bodyById(w2, 't');
  const angle = deg(Math.atan2(-s.x, s.y - 20));
  check('wick: a glancing contact deflects the bowl a little and bleeds little of its run', angle > 0.5 && angle < 12 && (s.y - 20) / (free.end.y - 20) > 0.85 && Math.hypot(t.x - (2 * DIM.BOWL_R - 0.006), t.y - 20) < 0.5,
    `deflected ${angle.toFixed(1)} deg, ran on ${(s.y - 20).toFixed(2)} m of ${(free.end.y - 20).toFixed(2)}; struck bowl moved ${Math.hypot(t.x - 0.121, t.y - 20).toFixed(2)} m`);
  // renderer fields
  const w3 = createWorld({ greenSpeed: 14 });
  const sd = solveDraw({ from: { x: 0, y: 2 }, target: { x: 0, y: 29 }, bias: -1 });
  const b = w3.deliver({ id: 'r', x: 0, y: 2, aim: sd.aim, speed: sd.speed, bias: -1 });
  const lean0 = b.roll.lean;
  w3.step(7); const mid = { lean: b.roll.lean, spin: b.roll.spin, heading: b.heading };
  w3.settle();
  const q = PH.orientation(b);
  check('renderer fields: lean grows as it slows (to ~18 deg at rest), spin = distance / R, heading turns into the bias, unit quaternion',
    lean0 < mid.lean && mid.lean < b.roll.lean && Math.abs(deg(b.roll.lean) - 17.8) < 0.5 && Math.abs(b.roll.spin * DIM.BOWL_R - sd.speed ** 2 / (2 * decelFor(14))) < 1e-9 && b.heading < mid.heading && mid.heading < sd.aim && Math.abs(Math.hypot(...q) - 1) < 1e-12,
    `lean ${deg(lean0).toFixed(1)} -> ${deg(mid.lean).toFixed(1)} -> ${deg(b.roll.lean).toFixed(1)} deg; spin ${(b.roll.spin / (2 * Math.PI)).toFixed(0)} turns`);
}

// ------------------------------------------------------------------------------------------------ 15 determinism, snapshot
{
  const a = JSON.stringify(randomEnd(42).snapshot()), b = JSON.stringify(randomEnd(42).snapshot());
  check('determinism: the same end twice is bit-identical', a === b);
  const mk = () => { const w = createWorld({ greenSpeed: 15, seed: 3 }); w.placeJack(0.1, 28); for (let i = 0; i < 6; i++) w.placeBowl({ id: 'p' + i, x: -0.3 + i * 0.13, y: 28.2, bias: -1 }); w.deliver({ id: 'd', x: 0, y: 2, aim: 0.01, speed: 8, bias: -1 }); return w; };
  const w1 = mk(); w1.settle();
  const w2 = mk(); while (w2.isMoving()) w2.step(1 / 60);
  const w3 = mk(); while (w3.isMoving()) w3.step(1 / 37);
  const bodiesJ = (w) => JSON.stringify(w.snapshot().bodies);
  check('determinism: step(1/60) loop, step(1/37) loop and settle() give identical results', bodiesJ(w1) === bodiesJ(w2) && bodiesJ(w1) === bodiesJ(w3));
  let same = 0, evSame = 0;
  for (const seed of [3, 17, 29, 41, 77, 123, 250, 299]) {
    // event times are absolute world times and the step() world delivers each bowl a little later (at a frame
    // boundary), so compare them relative to each delivery
    const evA = [], evB = [];
    const rel = (arr) => (w, e) => { const t0 = e.length ? e[0].t : 0; arr.push(...e.map((x) => ({ ...x, t: Math.round((x.t - t0) * 1e9) }))); };
    const a1 = randomEnd(seed, 14, rel(evA)), a2 = randomEnd(seed, 14, rel(evB), 1 / 60);
    if (bodiesJ(a1) === bodiesJ(a2)) same++;
    if (JSON.stringify(evA) === JSON.stringify(evB)) evSame++;
  }
  check('determinism: 8 full random 16-bowl ends played with step(1/60) equal settle() exactly (bodies and events)', same === 8 && evSame === 8, `${same}/8 bodies, ${evSame}/8 event lists`);
  const w4 = mk(); for (let i = 0; i < 300; i++) w4.step(1 / 60);
  const snap = JSON.parse(JSON.stringify(w4.snapshot()));
  const c = w4.clone();
  w4.settle(); const end1 = bodiesJ(w4);
  w4.restore(snap); w4.settle(); const end2 = bodiesJ(w4);
  c.settle(); const end3 = bodiesJ(c);
  check('snapshot/restore (through JSON) and clone() reproduce the run exactly; the clone is independent', end1 === end2 && end1 === end3 && c.bodies[0] !== w4.bodies[0]);
}

// ------------------------------------------------------------------------------------------------ 16 performance
{
  const timeIt = (fn, n) => { for (let i = 0; i < Math.min(n, 200); i++) fn(i); const t = performance.now(); for (let i = 0; i < n; i++) fn(i); return (performance.now() - t) / n; };
  const tTraj0 = timeIt((i) => trajectory({ x: 0, y: 2, aim: 0.14 + i * 1e-7, speed: 3.9, bias: -1, greenSpeed: 14, n: 0 }), 50000);
  const tTraj40 = timeIt((i) => trajectory({ x: 0, y: 2, aim: 0.14 + i * 1e-7, speed: 3.9, bias: -1, greenSpeed: 14, n: 40 }), 20000);
  const tDraw = timeIt((i) => solveDraw({ from: { x: 0, y: 2 }, target: { x: 0.001 * (i % 100), y: 29 }, bias: -1, through: (i % 3) * 0.5 }), 20000);
  const tRun = timeIt((i) => solveRunning({ from: { x: 0, y: 2 }, target: { x: 0.001 * (i % 100), y: 29 }, bias: -1, weight: 0.75 }), 20000);
  const tEnd = timeIt((i) => randomEnd(1000 + i), 40);
  const tOne = timeIt(() => { const w = createWorld({ greenSpeed: 14 }); w.deliver({ id: 'b', x: 0, y: 2, aim: 0.144, speed: 3.9, bias: -1 }); w.settle(); }, 300);
  console.log(`   trajectory (end + shoulder only) ${(tTraj0 * 1000).toFixed(1)} us; with 40 points ${(tTraj40 * 1000).toFixed(1)} us`);
  console.log(`   solveDraw ${(tDraw * 1000).toFixed(1)} us; solveRunning ${(tRun * 1000).toFixed(1)} us`);
  console.log(`   one lone 27 m draw settled in the world ${tOne.toFixed(2)} ms; a whole 16-bowl end (16 deliveries, each settled) ${tEnd.toFixed(1)} ms = ${(tEnd / 16).toFixed(2)} ms per delivery`);
  check('performance: trajectory in tens of microseconds', tTraj0 < 0.05 && tTraj40 < 0.1);
  check('performance: solvers well under a millisecond', tDraw < 0.2 && tRun < 0.2);
  check('performance: settle() per delivery into a 16-bowl head in a few ms', tEnd / 16 < 5);
}

console.log(`\n${pass} passed, ${fail} failed`);
process.exit(fail ? 1 : 0);

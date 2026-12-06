// physics.js - deterministic lawn bowls physics in a standalone JavaScript module.
// Runs unchanged in Node 24 and the browser.  Units: metres, seconds, kilograms, radians.
// Coordinate frame: origin at the rear-ditch edge on the centre line, +y up the green to the front
// ditch at y = L, +x to the bowler's right, side boundaries x = +/- W/2.  Angles (aim, heading) are measured from +y,
// positive toward +x.  bias -1 curves left (a right-hander's forehand), +1 curves right, jack 0.
//
// ===================================================================================================== THE MODEL
// 1. A lone bowl on its running surface (Brearley & Bolt 1958; Brearley 1961; Cross 1998; Wheatland et al. 2020)
//    * Green speed is the time T, in seconds, for a draw to stop after 27 m (World Bowls).
//      Representing the green with a single speed assumes deceleration is
//      (close to) independent of speed; Cross (1998) and Brearley & de Mestre (rolling of a ball on a deformable
//      surface, J. Aust. Math. Soc. B) treat the bowl's deceleration on grass as essentially constant.  Constant a it
//      is; then v0 = a*T and the time to any draw length D is T*sqrt(D/27).
//    * Bias: the bowl's centre of mass sits a fraction of a millimetre off its rolling plane.  Gravity's torque about
//      the contact point is horizontal and along the direction of travel; the spin angular momentum precesses, so the
//      heading turns at   Omega = M g a c / ((B + M a^2) v)  =  K / v     (Wheatland et al. 2020, eq. 42 with the
//      lawn-bowl mode theta_c = 0 and path radius R >> c; the same result as Brearley & Bolt and Cross).
//      With constant deceleration the heading after slowing from v0 to v is  phi = phi0 + (K/a) ln(v0/v), and the
//      position has a closed form (complex Z = y + i x):
//          Z(v) - Z0 = e^{i phi0} (v0^2/a) (1 - u^{2 - i c}) / (2 - i c),    u = v/v0,   c = bias*K/a.
//      Consequences that fall straight out (and that bowlers know):
//        - the path is almost straight out of the hand and hooks at the end;
//        - the angle between the delivery line and the line to the rest point is atan(c/2), the SAME for every
//          length on a given green (the aiming angle is length-independent; bowlers move the aiming point out on the
//          bank in proportion to length);
//        - the shoulder (widest point from the mat-to-rest line) is where the heading equals that chord angle: at
//          1 - 1/e = 63% of the way for small c (consistent with coaching estimates of roughly two thirds);
//        - c = K/a and a ~ 54/T^2, so a faster green takes more green, roughly as T^2;
//        - a bowl that passes a point while still moving (yard on, running shot, drive) has turned less by then, so
//          its line to that point is tighter; a drive is nearly straight.
//    * The end of the roll.  Omega = K/v diverges as v -> 0 (the path radius v^2/K shrinks to zero; the position still
//      converges because v ln v -> 0).  A real bowl does not do that: as it slows it tilts toward its bias side,
//      finishing at about 18 degrees (Judson 2002), and a body rolling on its side cannot turn tighter than the
//      rolling-cone radius of that tilt, Rc = R / tan(18 deg) ~ 0.20 m.  So once the gyroscopic radius v^2/K falls to
//      Rc (at v_c = sqrt(K Rc) ~ 0.13 m/s, the last ~3 cm of a draw) the bowl runs out on a circular arc of radius Rc
//      as it stops (closed form; curvature continuous at v_c).  That adds K/(2a) rad of final hook.  The renderer gets
//      a lean that grows as the bowl slows, reaching the 18 degree rest tilt.
//
// 2. Collisions (2D discs, impulse-based, continuous)
//    * Bowl size 5: 127 mm, ~1.55 kg; jack 63-64 mm, 225-285 g (see DIM).  Normal impulse with restitution
//      (bowl-bowl 0.80, fitted below; bowl-jack 0.75: the jack's lower centre height sends part of the impulse into
//      the turf), a little tangential friction (mu 0.06, ball-on-ball), restitution falling to 0 below ~1 cm/s so
//      resting contacts in a tight head are inelastic and jitter-free.  Touching bodies are resolved by sequential
//      impulses, so a plant (A struck into touching B) transfers through to B.
//    * Continuous: every sub-step finds the earliest time of impact of any pair (swept discs) and of any ditch
//      crossing, advances everything exactly to it, resolves, and continues.  Nothing tunnels at any speed.
//    * After an impact a body's spin no longer matches its velocity: it SLIDES on the grass (friction mu_s g, slip
//      decays at mu_s g (1 + 1/k)) until it rolls again at (v + k u)/(1 + k) (angular momentum about the contact
//      point is conserved).  This gives the real follow-through of a striking bowl (it keeps its topspin), and a
//      struck jack or bowl settling to 1/(1+k) of its launch speed.  Check against Judson (2002), who measured
//      bowl-on-bowl impacts: full face, the struck bowl runs 45-49% of the striker's "notional run" (the distance it
//      had left) and the striker follows through 18-19%; at ~45 deg (9 cm off line) 22-30% and 58-59% with a 16-25
//      deg follow-through angle.  This model (e = 0.80, k = 0.43): full face 40% and 14%; 45 deg 20% and ~54% at
//      ~28 deg.  (In this model the two rolling speeds after a full-face hit always sum to the striker's speed,
//      so Judson's pair, whose square roots sum to 1.11, cannot both be matched; e = 0.80 splits the difference.)
//    * A struck bowl is no longer running on its proper surface: it keeps its physical orientation (heading of its
//      running plane and the side its bias is on) and realigns over ~0.6 m of rolling.  While misaligned its bias
//      is reduced (x cos^2 of the misalignment) and wobbles (deterministic, phase tied to its spin).  The bias side is
//      physical, so a bowl knocked forward keeps its bias sense relative to its travel; a bowl knocked BACK toward the
//      mat rolls backwards on its running surface and curls the other way relative to its own travel (the same way
//      as seen from the mat).
//
// 3. Ditches and sides: a centre crossing y = L drops the body into the front ditch at (x where it crossed,
//    L + r), at rest, inDitch = true, ditch = 'front'; y < 0 likewise into the rear ditch (ditch = 'rear').  Ditched bodies take no further part in
//    collisions on the green (they are below it) and are nudged sideways so they never overlap each other.  Sides are
//    open; 'side' fires when a centre crosses x = +/- W/2 outward; `out` is set at rest when the body is wholly
//    outside the boundary (|x| - r > W/2).
//
// ===================================================================================================== CALIBRATION
// Main reference: Rob Judson, "Lawn Bowl Dynamics" (July 2002, club coaching paper):
//   * deceleration constant, a = 54 / T^2 (14 s: 0.28 m/s^2); release speed for 27 m: 16.2 km/h at 12 s, 13.9 at
//     14 s, 10.8 at 18 s (this model: 16.3, 14.0, 11.1; the small excess is the curved path, longer than 27 m);
//   * aiming angle (between the delivery line and the line to the object) A = arctan(0.05 / a) for pre-1987 bowls,
//     and about 82% of that for modern bowls. Aim stays similar across draw lengths and widens on faster greens.
//   * centre-of-gravity offset 0.9 mm (pre-1987) and 0.75 mm (modern); bowls tilt to about 18 deg as they stop;
//   * drives measured on speed guns at 30-50 km/h, about 3x draw delivery speed;
//   * wobble reduces the effective bias; impact experiments as above.
// The default bowl uses c = 0.75 mm in eq. 42, K = g c / (R (1 + k)) = 0.081 m/s^2, with NO fitting.  It reproduces
// Judson's modern aiming angles within 0.5 deg: 10 s 4.3 (Judson x0.82: 4.3), 12 s 6.1 (6.3), 14 s 8.3 (8.5),
// 16 s 10.7 (11.0), 18 s 13.3 (13.8). See the calibration table in the test output.
//
// ===================================================================================================== RENDERER FIELDS
// body.heading  direction of the bowl's running plane (forward, perpendicular to its symmetry axis), from +y, positive
//               to +x.  Equals the travel direction for a cleanly running bowl; differs after a hit until realigned.
// body.roll     { spin, lean, wobble }
//               spin   radians the bowl has rolled about its symmetry axis (rings turning); for the jack, see q.
//               lean   radians the symmetry axis is tipped so the BIAS side is down (leans into its bias as it slows).
//               wobble extra signed tilt from wobble after a hit (add to lean).
// orientation(body) -> quaternion [w, x, y, z] in the world frame X = +x (right), Y = +y (up the green), Z = up.
//               Model frame for a bowl: symmetry axis along +X with the bias (small-ring) side at +X, forward +Y,
//               up +Z.  For the jack it is the integrated rolling rotation (body.q).
//
// ===================================================================================================== ADDITIONAL MODEL OPTIONS
// PARAMS (the model constants), paceForWeight(w), orientation(body), trajectory({..., n, times, biasK}),
// deliver/placeBowl/solve*({..., biasK}) per-bowl bias strength (1 = default mid bias; ~0.85 narrow, ~1.15 wide).
// 'ditch' events carry end: 'front' | 'rear'; a ditched body also gets a 'stop' event.  body.inDitch is a boolean;
// body.ditch says which ('front' | 'rear' | null).  placeJack(x, y, { inDitch }) and placeBowl({ ..., inDitch })
// put a body at rest in a ditch (true or 'front' = front ditch at y = L + r; 'rear' at y = -r), keeping its x.
//
// ===================================================================================================== EVENTS, TIME, DETERMINISM
// * Events returned by step()/settle() are in time order (t = world time).  Every body that moves ends with a 'stop'
//   (a ditched body gets 'ditch' then 'stop').  'hit' fires once per fresh contact (speed = closing speed); a
//   sustained push between bodies still touching is not re-reported unless it is a re-strike above 0.2 m/s.
// * Contact is disc on disc at exactly r_a + r_b; bodies in contact rest touching (gap ~1e-9 m), never overlapping.
// * Fixed internal sub-step SUBSTEP (1/120 s).  step(dt) runs whole sub-steps and carries the remainder.  A clean
//   lone run is a pure function of (tick - delivery tick), so stretches where nothing can touch anything are jumped
//   in one evaluation with bit-identical results; step() loops, settle() and snapshot/restore/clone agree exactly,
//   and a delivery behaves identically whatever the world clock reads.  Deterministic across runs in one JS engine
//   (Node and Chrome share V8's Math library); other engines could differ in the last bit of Math.sin/log.

const G = 9.80665;
const TAU = Math.PI * 2;

// --------------------------------------------------------------------------------------------- dimensions (cited)
export const DIM = Object.freeze({
  // Size 5 bowl: 127 mm diameter (Drakes Pride Professional and Taylor listings, mastersofgames.com, bowls.co.uk size
  // guides); Laws of the Sport of Bowls allow 112-134 mm.  Heavy size 5 is 1.53-1.58 kg (bowls.co.uk; Drakes Pride
  // 1.52 medium / 1.58 heavy); we use 1.55 kg (Laws: max 1.59 kg).
  BOWL_R: 0.0635,
  BOWL_M: 1.55,
  // Jack (Laws of the Sport of Bowls, Crystal Mark 3rd edn, Law 3): 63-64 mm diameter, 225-285 g.
  JACK_R: 0.0318,
  JACK_M: 0.255,
  // Green 31-40 m in the line of play (Laws); 37 m default.  Outdoor rinks 4.3-5.8 m wide; 5.0 m is typical for
  // major events (WA Sports Dimensions Guide).  Ditch 200-380 mm wide (Laws).  Mat 600 x 360 mm (Laws).
  GREEN_L: 37,
  RINK_W: 5.0,
  DITCH_W: 0.25,
  MAT_L: 0.6,
  MAT_W: 0.36,
  GREEN_SPEED_DIST: 27, // the green-speed definition distance
});

// --------------------------------------------------------------------------------------------- model constants
const P = {
  SUBSTEP: 1 / 120,          // fixed internal sub-step (s); independent of the dt passed to step()
  BIAS_OFFSET: 0.00075,      // m, centre-of-gravity offset of a modern (post-1987 master bowl) bowl (Judson 2002)
  BOWL_KI: 0.43,             // bowl moment of inertia about its rolling axis / (M R^2) (near-spherical, flattened sides)
  JACK_KI: 0.4,              // solid sphere
  JACK_DECEL: 1.0,           // jack deceleration / bowl deceleration (rolling resistance per unit weight ~ equal)
  MU_SLIDE: 0.35,            // sliding friction, hard ball on mown grass (after impacts)
  E_BOWL_BOWL: 0.80,         // fitted to Judson's measured wresting / follow-through fractions (see header)
  E_BOWL_JACK: 0.75,
  E_SLOW_V0: 0.01,           // below this closing speed restitution is 0 (resting contact) ...
  E_SLOW_V1: 0.05,           // ... rising linearly to full above this
  MU_CONTACT: 0.06,          // ball-on-ball tangential friction
  ALIGN_LEN: 0.6,            // m of rolling for a struck bowl to settle back onto its running surface (1/e)
  WOBBLE_LEAN: 0.30,         // rad of wobble tilt at full misalignment
  WOBBLE_BIAS: 0.5,          // fractional modulation of the bias while wobbling
  WOBBLE_FREQ: 0.5,          // wobble cycles per spin revolution
  LEAN_MAX: 0.31,            // rad, lean into the bias at rest ("about 18 degrees", Judson 2002)
  LEAN_V: 0.25,              // m/s, speed scale of the lean
  CONTACT_TOL: 1e-6,         // m, gap treated as touching
  PACE_A: 0.1238, PACE_B: 4.3, // paceForWeight: speed at the target = A (e^{B w} - 1): 0.75 -> 3.0 m/s, 1 -> 9.0 m/s
};
let K_DEFAULT = 0;           // bias constant of the default bowl (m/s^2), computed below from the calibration

// --------------------------------------------------------------------------------------------- lone-run closed form
// run = { x0, y0, ph0, c0, s0, v0, a, q (signed K), c, vc, Om, tau1, x1, y1, ph1, tauStop, t0 }
// R here is the bowl radius; the end-of-roll curvature limit is the rolling-cone radius Rc = R / tan(LEAN_MAX)
function makeRun(x0, y0, ph0, v0, a, q, R, t0) {
  const Rc = R / Math.tan(P.LEAN_MAX);
  const vc = q !== 0 ? Math.sqrt(Math.abs(q) * Rc) : 0;
  const run = { x0, y0, ph0, c0: Math.cos(ph0), s0: Math.sin(ph0), v0, a, q, c: q / a, vc, Rc,
    sg: Math.sign(q), A2: Math.min(v0, vc), tau1: 0, x1: x0, y1: y0, ph1: ph0, tauStop: v0 / a, t0 };
  if (v0 > vc) {
    run.tau1 = (v0 - vc) / a;
    const o = { x: 0, y: 0, ph: 0, v: 0 };
    phase1(run, vc, o);
    run.x1 = o.x; run.y1 = o.y; run.ph1 = o.ph;
  }
  return run;
}

function phase1(run, v, o) {
  const { v0, a, c } = run;
  let Pr = 0, Pi = 0, ang = 0;
  if (v > 0) {
    const u = v / v0;
    const L = Math.log(v0 / v);
    ang = c * L;
    const u2 = u * u;
    Pr = u2 * Math.cos(ang); Pi = u2 * Math.sin(ang);
  }
  const Nr = 1 - Pr, Ni = -Pi, den = 4 + c * c, sc = v0 * v0 / a / den;
  const Wr = (2 * Nr - c * Ni) * sc, Wi = (c * Nr + 2 * Ni) * sc;
  o.y = run.y0 + Wr * run.c0 - Wi * run.s0;
  o.x = run.x0 + Wr * run.s0 + Wi * run.c0;
  o.ph = run.ph0 + ang;
  o.v = v;
}

// displacement (along, lateral) of a body starting at speed A with decel a and constant turn rate Om for time t,
// in the frame of its initial heading.  Om = 0 -> straight.
function arcDisp(A, a, Om, t, out) {
  const w = Om * t;
  if (Math.abs(w) < 1e-6) {
    const along = A * t - 0.5 * a * t * t;
    // lateral to second order: integral of (A - a s) * Om s ds
    out.al = along - (Om * Om) * (A * t * t * t / 6 - a * t * t * t * t / 8);
    out.la = Om * (A * t * t / 2 - a * t * t * t / 3);
    return;
  }
  const cE = Math.cos(w), sE = Math.sin(w), B = A - a * t;
  const X1 = B * cE - A, Y1 = B * sE, O2 = Om * Om;
  out.al = Y1 / Om - a * (cE - 1) / O2;
  out.la = -X1 / Om - a * sE / O2;
}
const _arc = { al: 0, la: 0 };

// state of a lone run at time tau after delivery -> o {x, y, ph, v, s (arc length)}
function evalRun(run, tau, o) {
  if (tau > run.tauStop) tau = run.tauStop;
  if (tau < 0) tau = 0;
  const a = run.a;
  if (tau <= run.tau1) {
    phase1(run, run.v0 - a * tau, o);
    if (tau === run.tauStop) o.v = 0;
  } else {
    // phase 2: a circular arc of the rolling-cone radius Rc while the bowl decelerates to rest
    const tp = tau - run.tau1;
    const sArc = run.A2 * tp - 0.5 * a * tp * tp, th = sArc / run.Rc;
    const al = run.Rc * Math.sin(th), la = run.sg * run.Rc * (1 - Math.cos(th));
    const c1 = Math.cos(run.ph1), s1 = Math.sin(run.ph1);
    o.y = run.y1 + al * c1 - la * s1;
    o.x = run.x1 + al * s1 + la * c1;
    o.ph = run.ph1 + run.sg * th;
    o.v = tau >= run.tauStop ? 0 : run.A2 - a * tp;
  }
  o.s = run.v0 * tau - 0.5 * a * tau * tau;
  return o;
}

// complex chord (along, lateral relative to the delivery direction) from delivery to the point where speed = vt
function chordTo(v0, vt, a, q, R, out) {
  const run = makeRun(0, 0, 0, v0, a, q, R, 0);
  const o = evalRun(run, (v0 - vt) / a, _tmpO);
  out.al = o.y; out.la = o.x; out.ph = o.ph;
  return out;
}
const _tmpO = { x: 0, y: 0, ph: 0, v: 0, s: 0 };

// --------------------------------------------------------------------------------------------- green speed
const _decelCache = new Map();
function decelForK(T, K) {
  // a such that a bowl with bias constant K, delivered at v0 = a T, comes to rest 27 m (straight line) from delivery.
  let a = 2 * DIM.GREEN_SPEED_DIST / (T * T);
  const ch = { al: 0, la: 0, ph: 0 };
  for (let i = 0; i < 30; i++) {
    chordTo(a * T, 0, a, K, DIM.BOWL_R, ch);
    const d = Math.hypot(ch.al, ch.la);
    const an = a * DIM.GREEN_SPEED_DIST / d;
    if (Math.abs(an - a) < 1e-15) { a = an; break; }
    a = an;
  }
  return a;
}
export function decelFor(greenSpeed) {
  const T = +greenSpeed;
  if (!(T > 0)) throw new Error('decelFor: greenSpeed must be > 0 seconds');
  let a = _decelCache.get(T);
  if (a === undefined) { a = decelForK(T, K_DEFAULT); _decelCache.set(T, a); }
  return a;
}

// K of the default bowl from its centre-of-gravity offset (Wheatland et al. 2020 eq. 42, theta_c = 0, R_path >> c):
//   Omega = g c / (R (1 + k) v)   =>   K = g c / (R (1 + k))
K_DEFAULT = G * P.BIAS_OFFSET / (DIM.BOWL_R * (1 + P.BOWL_KI));

export const PARAMS = Object.freeze({ ...P, K_BIAS: K_DEFAULT, G });

export function paceForWeight(w) {
  const x = Math.max(0, Math.min(1, +w || 0));
  return P.PACE_A * (Math.exp(P.PACE_B * x) - 1);
}

function wrapPi(t) {
  t = t % TAU;
  if (t > Math.PI) t -= TAU; else if (t <= -Math.PI) t += TAU;
  return t;
}

// --------------------------------------------------------------------------------------------- trajectory
function geomOf(geom) {
  return { L: geom && geom.L != null ? geom.L : DIM.GREEN_L, W: geom && geom.W != null ? geom.W : DIM.RINK_W,
    ditchW: geom && geom.ditchW != null ? geom.ditchW : DIM.DITCH_W, matY: geom && geom.matY != null ? geom.matY : 2 };
}
function bodyK(bias, biasK) { return bias ? Math.sign(bias) * K_DEFAULT * (biasK == null ? 1 : biasK) : 0; }

// first time in (tA, tB] at which the run's y crosses below 0 or above L (assuming at most one crossing in the bracket)
function bisectCross(run, tA, tB, lim, o) {
  // lim: the y-line; sign: crossing upward if lim > y(tA)
  evalRun(run, tA, o); const up = o.y < lim;
  let lo = tA, hi = tB;
  for (let i = 0; i < 200 && hi - lo > 1e-13; i++) {
    const mid = 0.5 * (lo + hi);
    evalRun(run, mid, o);
    if ((o.y >= lim) === up) hi = mid; else lo = mid;
  }
  return hi;
}

export function trajectory({ x, y, aim, speed, bias = -1, biasK = 1, greenSpeed = 14, geom, n = 40, times, ditch = true } = {}) {
  const g = geomOf(geom);
  const a = decelFor(greenSpeed);
  const q = bodyK(bias, biasK);
  const run = makeRun(x, y, aim, Math.max(0, speed), a, q, DIM.BOWL_R, 0);
  const o = { x: 0, y: 0, ph: 0, v: 0, s: 0 };
  // end: rest, or the ditch crossing
  let tEnd = run.tauStop, inDitch = null;
  if (ditch) {
    const N = 64; let prevY = y;
    const outside = (yy) => yy > g.L || yy < 0;
    if (!outside(y)) {
      for (let i = 1; i <= N; i++) {
        const t = run.tauStop * i / N;
        evalRun(run, t, o);
        if (outside(o.y)) {
          const lim = o.y > g.L ? g.L : 0;
          tEnd = bisectCross(run, run.tauStop * (i - 1) / N, t, lim, o);
          inDitch = lim === 0 ? 'rear' : 'front';
          break;
        }
        prevY = o.y;
      }
    }
  }
  evalRun(run, tEnd, o);
  const end = { x: o.x, y: o.y, t: tEnd, v: o.v, heading: o.ph };
  if (inDitch) { end.inDitch = true; end.ditch = inDitch; end.y = inDitch === 'front' ? g.L + DIM.BOWL_R : -DIM.BOWL_R; end.v = 0; }
  // the shoulder: the point where the heading is parallel to the chord from delivery to the end
  const ex = o.x - x, ey = o.y - y;
  const chordAng = Math.atan2(ex, ey);
  const rel = wrapPi(chordAng - aim);
  let tw = tEnd * 0.5;
  if (q !== 0 && Math.abs(rel) > 1e-12) {
    const L1 = rel / run.c; // ln(v0/v*) in phase 1
    const vStar = run.v0 * Math.exp(-L1);
    if (L1 > 0 && vStar >= run.vc) tw = (run.v0 - vStar) / a;
    else if (L1 > 0) {
      const sA = Math.abs(rel - (run.ph1 - aim)) * run.Rc;
      tw = run.tau1 + (run.A2 - Math.sqrt(Math.max(0, run.A2 * run.A2 - 2 * a * sA))) / a;
    }
    tw = Math.max(0, Math.min(tEnd, tw));
  }
  evalRun(run, tw, o);
  const widest = { x: o.x, y: o.y, t: tw, off: (o.x - x) * Math.cos(chordAng) - (o.y - y) * Math.sin(chordAng) };
  const points = [];
  if (times) {
    for (const t of times) { evalRun(run, Math.min(t, tEnd), o); points.push({ x: o.x, y: o.y, t: Math.min(t, tEnd), v: o.v }); }
  } else if (n > 1) {
    // uniform in arc length
    const sEnd = run.v0 * tEnd - 0.5 * a * tEnd * tEnd;
    for (let i = 0; i < n; i++) {
      const s = sEnd * i / (n - 1);
      const disc = Math.max(0, run.v0 * run.v0 - 2 * a * s);
      const t = i === n - 1 ? tEnd : (run.v0 - Math.sqrt(disc)) / a;
      evalRun(run, t, o);
      points.push({ x: o.x, y: o.y, t, v: o.v });
    }
  }
  return { points, end, widest };
}

// --------------------------------------------------------------------------------------------- solvers
// find v0 so a bowl that is at speed vt passes a point at straight-line distance D; returns chord info
function solveV0(D, vt, a, q, R) {
  const ch = { al: 0, la: 0, ph: 0 };
  const f = (v0) => { chordTo(v0, vt, a, q, R, ch); return Math.hypot(ch.al, ch.la) - D; };
  let v0 = Math.sqrt(vt * vt + 2 * a * D);
  let f0 = f(v0);
  let v1 = Math.sqrt(vt * vt + 2 * a * D * (1 + 0.01)) + 1e-6, f1 = f(v1);
  for (let i = 0; i < 40 && Math.abs(f1) > 1e-12; i++) {
    const d = f1 - f0;
    if (d === 0) break;
    const v2 = Math.max(vt + 1e-9, v1 - f1 * (v1 - v0) / d);
    v0 = v1; f0 = f1; v1 = v2; f1 = f(v1);
  }
  chordTo(v1, vt, a, q, R, ch);
  return { v0: v1, al: ch.al, la: ch.la };
}

export function solveDraw({ from, target, bias = -1, biasK = 1, through = 0, greenSpeed = 14, geom } = {}) {
  const a = decelFor(greenSpeed);
  const q = bodyK(bias, biasK);
  const dx = target.x - from.x, dy = target.y - from.y, D = Math.hypot(dx, dy);
  const vt = Math.sqrt(2 * a * Math.max(0, through));
  const s = solveV0(D, vt, a, q, DIM.BOWL_R);
  const aim = Math.atan2(dx, dy) - Math.atan2(s.la, s.al);
  const run = makeRun(from.x, from.y, aim, s.v0, a, q, DIM.BOWL_R, 0);
  const o = evalRun(run, run.tauStop, { x: 0, y: 0, ph: 0, v: 0, s: 0 });
  return { aim, speed: s.v0, bias, biasK, end: { x: o.x, y: o.y }, time: run.tauStop, timeAtTarget: (s.v0 - vt) / a };
}

export function solveRunning({ from, target, bias = -1, biasK = 1, pace, weight, greenSpeed = 14, geom } = {}) {
  const a = decelFor(greenSpeed);
  const q = bodyK(bias, biasK);
  const vt = pace != null ? Math.max(0, +pace) : paceForWeight(weight == null ? 0.75 : weight);
  const dx = target.x - from.x, dy = target.y - from.y, D = Math.hypot(dx, dy);
  const s = solveV0(D, vt, a, q, DIM.BOWL_R);
  const aim = Math.atan2(dx, dy) - Math.atan2(s.la, s.al);
  return { aim, speed: s.v0, bias, biasK, speedAtTarget: vt, time: (s.v0 - vt) / a };
}

// --------------------------------------------------------------------------------------------- orientation
function qmul(a0, a1, a2, a3, b0, b1, b2, b3, o) {
  o[0] = a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3;
  o[1] = a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2;
  o[2] = a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1;
  o[3] = a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0;
  return o;
}
export function orientation(b) {
  if (b.kind === 'jack') return [b.q0, b.q1, b.q2, b.q3];
  // q = Rz(-heading) * Ry(sigma*(lean+wobble)) * Rx(-spin) * B(sigma)
  const h = -b.heading / 2, l = (b.sigma || 1) * (b.roll.lean + b.roll.wobble) / 2, sp = -b.roll.spin / 2;
  const o = [0, 0, 0, 0];
  qmul(Math.cos(h), 0, 0, Math.sin(h), Math.cos(l), 0, Math.sin(l), 0, o);
  qmul(o[0], o[1], o[2], o[3], Math.cos(sp), Math.sin(sp), 0, 0, o);
  if ((b.sigma || 1) < 0) qmul(o[0], o[1], o[2], o[3], 0, 0, 0, 1, o); // Rz(pi)
  return o;
}

// --------------------------------------------------------------------------------------------- impact
function restitution(bi, bj, vn) {
  const e = (bi.kind === 'jack' || bj.kind === 'jack') ? P.E_BOWL_JACK : P.E_BOWL_BOWL;
  if (vn <= P.E_SLOW_V0) return 0;
  if (vn >= P.E_SLOW_V1) return e;
  return e * (vn - P.E_SLOW_V0) / (P.E_SLOW_V1 - P.E_SLOW_V0);
}
// impulse between discs i and j; n = unit normal from i to j; vn = (vi - vj).n > 0 (closing).  Changes linear
// velocities only (spin is unchanged at the instant of impact).  Returns { Jn, Jt, e }.
function pairImpulse(bi, bj, nx, ny, vn) {
  const e = restitution(bi, bj, vn);
  const imi = 1 / bi.m, imj = 1 / bj.m;
  const Jn = (1 + e) * vn / (imi + imj);
  bi.vx -= Jn * nx * imi; bi.vy -= Jn * ny * imi;
  bj.vx += Jn * nx * imj; bj.vy += Jn * ny * imj;
  // tangential friction (never more than stops the sliding of the contact)
  const rvx = bi.vx - bj.vx, rvy = bi.vy - bj.vy, rn = rvx * nx + rvy * ny;
  const tx = rvx - rn * nx, ty = rvy - rn * ny, tm = Math.hypot(tx, ty);
  let Jt = 0;
  if (tm > 1e-12) {
    const imt = imi * (1 + 1 / bi.ki) + imj * (1 + 1 / bj.ki);
    Jt = Math.min(P.MU_CONTACT * Jn, tm / imt);
    const ex = tx / tm, ey = ty / tm;
    bi.vx -= Jt * ex * imi; bi.vy -= Jt * ey * imi;
    bj.vx += Jt * ex * imj; bj.vy += Jt * ey * imj;
  }
  return { Jn, Jt, e };
}
// test hook (outside the public API)
export const _internal = { pairImpulse, evalRun, makeRun };

// --------------------------------------------------------------------------------------------- world
// the mutable per-step state of a body (copied to and from per-body scratch during a sub-step)
function copyState(d, s) {
  d.x = s.x; d.y = s.y; d.vx = s.vx; d.vy = s.vy; d.ux = s.ux; d.uy = s.uy; d.heading = s.heading;
  d.spin = s.spin; d.lean = s.lean; d.wobble = s.wobble; d.wob = s.wob; d.wamp = s.wamp; d.mode = s.mode;
  d.moving = s.moving; d.q0 = s.q0; d.q1 = s.q1; d.q2 = s.q2; d.q3 = s.q3;
}

function hashStr(s) {
  let h = 2166136261 >>> 0;
  s = String(s);
  for (let i = 0; i < s.length; i++) { h ^= s.charCodeAt(i); h = Math.imul(h, 16777619) >>> 0; }
  return h;
}

export function createWorld(opts = {}) {
  const greenSpeed = opts.greenSpeed != null ? opts.greenSpeed : 14;
  const geom = { L: opts.L != null ? opts.L : DIM.GREEN_L, W: opts.W != null ? opts.W : DIM.RINK_W,
    ditchW: opts.ditchW != null ? opts.ditchW : DIM.DITCH_W, matY: opts.matY != null ? opts.matY : 2 };
  const seed = opts.seed != null ? opts.seed : 1;
  const H = P.SUBSTEP;
  const a = decelFor(greenSpeed);
  let bodies = [];
  let ticks = 0, acc = 0;
  let contactTick = {}; // pair key -> last tick an impulse was applied (hit-event de-duplication only)

  const world = {
    geom, greenSpeed, seed, decel: a,
    get bodies() { return bodies; },
    get time() { return ticks * H; },
    placeJack, placeBowl, deliver, rollJack, remove, step, isMoving, settle, snapshot, restore, clone,
  };

  function newBody(kind, id) {
    const isJack = kind === 'jack';
    const b = {
      id, kind, team: null, owner: null, x: 0, y: 0, vx: 0, vy: 0, bias: 0, biasK: 1, moving: false,
      inDitch: false, ditch: null, out: false, heading: 0, roll: { spin: 0, lean: 0, wobble: 0 },
      r: isJack ? DIM.JACK_R : DIM.BOWL_R, m: isJack ? DIM.JACK_M : DIM.BOWL_M,
      // internal (documented in snapshot): rolling velocity u, physical bias side sigma, mode, lone-run record
      ux: 0, uy: 0, sigma: 0, K: 0, ki: isJack ? P.JACK_KI : P.BOWL_KI, dec: isJack ? a * P.JACK_DECEL : a,
      mode: 'rest', run: null, struck: false, spin: 0, lean: 0, wobble: 0,
      wob: (hashStr(id) ^ hashStr(seed)) % 6283 / 1000, wamp: 0, q0: 1, q1: 0, q2: 0, q3: 0,
    };
    return b;
  }
  function addBody(b) {
    if (bodies.some((o) => o.id === b.id)) throw new Error(`physics: body id '${b.id}' already exists`);
    bodies.push(b);
    return b;
  }
  function syncRoll(b) {
    const f = P.LEAN_V / (Math.sqrt(b.vx * b.vx + b.vy * b.vy) + P.LEAN_V);
    b.lean = b.kind === 'jack' ? 0 : P.LEAN_MAX * f * f;
    b.roll.spin = b.spin; b.roll.lean = b.lean; b.roll.wobble = b.wobble;
  }
  function setBias(b, bias, biasK) {
    b.bias = b.kind === 'jack' ? 0 : (bias ? Math.sign(bias) : 0);
    b.biasK = biasK == null ? 1 : biasK;
    b.sigma = b.bias;
    b.K = b.bias ? K_DEFAULT * b.biasK : 0;
  }

  // inDitch: true | 'front' | 'rear' puts the body at rest in that ditch at its x (y is set to L + r or -r)
  function ditchPlace(b, inDitch) {
    if (!inDitch) return;
    b.inDitch = true; b.ditch = inDitch === 'rear' ? 'rear' : 'front';
    b.y = b.ditch === 'front' ? geom.L + b.r : -b.r;
    b.out = Math.abs(b.x) - b.r > geom.W / 2;
  }
  function placeJack(x, y, opts = {}) {
    remove('jack');
    const b = newBody('jack', 'jack');
    b.x = x; b.y = y; ditchPlace(b, opts.inDitch); syncRoll(b);
    return addBody(b);
  }
  function placeBowl({ id, team = null, owner = null, x, y, bias = -1, biasK = 1, heading = 0, inDitch = false }) {
    const b = newBody('bowl', id);
    b.team = team; b.owner = owner; b.x = x; b.y = y; b.heading = heading;
    setBias(b, bias, biasK); ditchPlace(b, inDitch); syncRoll(b);
    return addBody(b);
  }
  function startRun(b, x, y, aim, speed) {
    b.x = x; b.y = y; b.heading = aim;
    b.vx = speed * Math.sin(aim); b.vy = speed * Math.cos(aim); b.ux = b.vx; b.uy = b.vy;
    if (speed > 0) {
      b.mode = 'clean'; b.moving = true;
      b.run = makeRun(x, y, aim, speed, b.dec, b.bias * b.K, b.r, ticks * H);
      b.run.k0 = ticks; b.run.spin0 = b.spin; b.run.qs0 = b.q0; b.run.qs1 = b.q1; b.run.qs2 = b.q2; b.run.qs3 = b.q3;
    }
    syncRoll(b);
    return addBody(b);
  }
  function deliver({ id, team = null, owner = null, x, y, aim, speed, bias = -1, biasK = 1 }) {
    const b = newBody('bowl', id);
    b.team = team; b.owner = owner; setBias(b, bias, biasK);
    return startRun(b, x, y, aim, speed);
  }
  function rollJack({ x, y, aim, speed }) {
    remove('jack');
    return startRun(newBody('jack', 'jack'), x, y, aim, speed);
  }
  function remove(id) { bodies = bodies.filter((b) => b.id !== id); }
  function isMoving() { for (const b of bodies) if (b.moving) return true; return false; }

  // ------------------------------------------------------------------ advancing one body (b -> s, by dt from tNow)
  const _o = { x: 0, y: 0, ph: 0, v: 0, s: 0 };
  // s: scratch with STATE_KEYS plus stopAt (time offset within dt at which it stopped, or -1)
  // (kEnd, offEnd): the end point as a tick index plus an offset within that tick.  Clean runs are evaluated at
  // tau = (kEnd - k0) H + offEnd, so the same instant reached by any route (sub-steps, events, jumps, a delivery
  // made at a different world time) gives bit-identical state.
  function advance(b, dt, tNow, s, kEnd, offEnd) {
    copyState(s, b);
    s.stopAt = -1;
    if (!b.moving) return s;
    let rem = dt, used = 0;
    if (b.mode === 'clean') {
      const run = b.run;
      const tau = (kEnd - run.k0) * H + offEnd;
      evalRun(run, tau, _o);
      s.x = _o.x; s.y = _o.y; s.heading = _o.ph;
      s.vx = _o.v * Math.sin(_o.ph); s.vy = _o.v * Math.cos(_o.ph); s.ux = s.vx; s.uy = s.vy;
      // absolute (not incremental), so the state is a pure function of time
      s.spin = run.spin0 + _o.s / b.r;
      if (b.kind === 'jack') {
        s.q0 = run.qs0; s.q1 = run.qs1; s.q2 = run.qs2; s.q3 = run.qs3;
        jackTurn(s, run.s0, run.c0, _o.s / b.r);
      }
      if (tau >= run.tauStop) { s.mode = 'rest'; s.moving = false; s.stopAt = Math.max(0, run.tauStop - (tau - dt)); s.vx = s.vy = s.ux = s.uy = 0; }
      return s;
    }
    let guard = 0;
    while (rem > 0 && s.moving && guard++ < 4) {
      if (s.mode === 'slip') {
        const t = slipStep(b, s, rem);
        rem -= t; used += t;
      } else {
        const t = rollStep(b, s, rem);
        if (!s.moving) { s.stopAt = used + t; break; }
        rem -= t; used += t;
      }
    }
    if (!s.moving && s.stopAt < 0) s.stopAt = used;
    return s;
  }
  function jackTurn(s, fx, fy, angle) {
    // rotate quaternion by `angle` about the rolling axis z x fwd = (-fy, fx, 0)
    if (angle === 0) return;
    const h = angle / 2, sn = Math.sin(h);
    const ax = -fy, ay = fx;
    const o = qmul(Math.cos(h), ax * sn, ay * sn, 0, s.q0, s.q1, s.q2, s.q3, _q);
    const nrm = Math.hypot(o[0], o[1], o[2], o[3]);
    s.q0 = o[0] / nrm; s.q1 = o[1] / nrm; s.q2 = o[2] / nrm; s.q3 = o[3] / nrm;
  }
  const _q = [0, 0, 0, 0];

  function slipStep(b, s, dt) {
    const wx = s.vx - s.ux, wy = s.vy - s.uy, wm = Math.hypot(wx, wy);
    const mg = P.MU_SLIDE * G;
    if (wm < 1e-9) { s.mode = 'roll'; return 0; }
    const rate = mg * (1 + 1 / b.ki), ts = wm / rate, t = Math.min(dt, ts);
    const ex = wx / wm, ey = wy / wm;
    const uxm = s.ux + 0.5 * (mg / b.ki) * ex * t, uym = s.uy + 0.5 * (mg / b.ki) * ey * t;
    s.x += s.vx * t - 0.5 * mg * ex * t * t;
    s.y += s.vy * t - 0.5 * mg * ey * t * t;
    rollBook(b, s, uxm, uym, t);
    if (t >= ts) {
      // exact common velocity (conserves angular momentum about the contact point)
      const k = b.ki;
      // ground friction conserves v + k u (angular momentum about the contact point), so the common rolling
      // velocity is (v + k u) / (1 + k)
      const vx = (s.vx + k * s.ux) / (1 + k), vy = (s.vy + k * s.uy) / (1 + k);
      s.vx = s.ux = vx; s.vy = s.uy = vy;
      s.mode = 'roll';
      if (Math.hypot(vx, vy) < 1e-7) { s.vx = s.vy = s.ux = s.uy = 0; s.mode = 'rest'; s.moving = false; }
    } else {
      s.vx -= mg * ex * t; s.vy -= mg * ey * t;
      s.ux += (mg / b.ki) * ex * t; s.uy += (mg / b.ki) * ey * t;
    }
    return t;
  }
  function rollBook(b, s, ux, uy, t) {
    // spin about the symmetry axis and jack rotation, from the rolling velocity u over time t
    const um = Math.hypot(ux, uy);
    if (um === 0) return;
    if (b.kind === 'jack') { jackTurn(s, ux / um, uy / um, um * t / b.r); s.spin += um * t / b.r; return; }
    const fx = Math.sin(s.heading), fy = Math.cos(s.heading);
    s.spin += (ux * fx + uy * fy) * t / b.r;
    s.wob += P.WOBBLE_FREQ * um * t / b.r;
  }
  function rollStep(b, s, dt) {
    const v = Math.hypot(s.vx, s.vy);
    if (v < 1e-7) { s.vx = s.vy = s.ux = s.uy = 0; s.mode = 'rest'; s.moving = false; return 0; }
    const ph = Math.atan2(s.vx, s.vy);
    const dec = b.dec;
    let t = dt, stop = false;
    if (v - dec * t <= 0) { t = v / dec; stop = true; }
    const vm = v - 0.5 * dec * t;
    let Om = 0, back = false, psiP = 0;
    if (b.K > 0) {
      const psi = wrapPi(ph - s.heading);
      back = Math.cos(psi) < 0;
      psiP = back ? wrapPi(psi - Math.PI) : psi;
      const cp = Math.cos(psiP), wamp = Math.abs(Math.sin(psiP));
      const vc = Math.sqrt(b.K * b.r / Math.tan(P.LEAN_MAX)), vv = Math.max(vm, vc);
      Om = (b.K * vm / (vv * vv)) * b.sigma * (back ? -1 : 1) * cp * cp * (1 + P.WOBBLE_BIAS * wamp * Math.sin(s.wob));
      s.wamp = wamp;
    }
    arcDisp(v, dec, Om, t, _arc);
    const c = Math.cos(ph), sn = Math.sin(ph);
    s.y += _arc.al * c - _arc.la * sn;
    s.x += _arc.al * sn + _arc.la * c;
    const ph2 = ph + Om * t, v2 = stop ? 0 : v - dec * t;
    // bookkeeping with the mid-step rolling velocity
    const phm = ph + 0.5 * Om * t;
    rollBook(b, s, vm * Math.sin(phm), vm * Math.cos(phm), t);
    if (b.kind === 'bowl') {
      const tgt = back ? ph2 + Math.PI : ph2;
      const d = wrapPi(tgt - s.heading);
      s.heading = wrapPi(s.heading + d * (1 - Math.exp(-vm * t / P.ALIGN_LEN)));
      s.wobble = P.WOBBLE_LEAN * s.wamp * Math.sin(s.wob);
    } else s.heading = wrapPi(ph2);
    s.vx = s.ux = v2 * Math.sin(ph2); s.vy = s.uy = v2 * Math.cos(ph2);
    if (stop) { s.vx = s.vy = s.ux = s.uy = 0; s.mode = 'rest'; s.moving = false; s.wobble = 0; }
    return t;
  }

  function commit(b, s) {
    copyState(b, s);
    if (b.mode !== 'clean') b.run = null;
    syncRoll(b);
  }

  // ------------------------------------------------------------------ events inside a sub-step
  let scratch = [];
  function scratchFor(i) { while (scratch.length <= i) scratch.push({}); return scratch[i]; }

  const _ev = [];
  function substep(out) {
    _ev.length = 0;
    substepInner(_ev);
    if (_ev.length > 1) {
      // time order (stable): several bodies can stop at different instants inside one sub-step
      const idx = _ev.map((e, i) => i);
      idx.sort((i, j) => (_ev[i].t - _ev[j].t) || (i - j));
      for (const i of idx) out.push(_ev[i]);
    } else if (_ev.length) out.push(_ev[0]);
  }
  function substepInner(events) {
    const t0 = ticks * H;
    let done = 0;
    const n = bodies.length;
    let iter = 0;
    while (done < H - 1e-15) {
      const rem = H - done, tNow = t0 + done;
      let anyMoving = false;
      for (let i = 0; i < n; i++) {
        const b = bodies[i], s = scratchFor(i);
        if (b.moving) { anyMoving = true; advance(b, rem, tNow, s, ticks + 1, 0); } else s.skip = true;
        s.skip = !b.moving;
      }
      if (!anyMoving) break;
      // earliest event fraction in [0,1]
      let fBest = 2, kind = 0, ei = -1, eEnd = 'front';
      for (let i = 0; i < n; i++) {
        const bi = bodies[i];
        if (!bi.moving) continue;
        const si = scratch[i];
        // ditch crossing
        if (!bi.inDitch && (si.y > geom.L || si.y < 0)) {
          const lim = si.y > geom.L ? geom.L : 0;
          let f;
          if (bi.mode === 'clean') {
            const tA = (ticks - bi.run.k0) * H + done, tB = (ticks + 1 - bi.run.k0) * H;
            const tc = bisectCross(bi.run, tA, tB, lim, _o);
            f = (tc - tA) / rem;
          } else f = (lim - bi.y) / (si.y - bi.y);
          f = Math.max(0, Math.min(1, f));
          if (f < fBest) { fBest = f; kind = 2; ei = i; eEnd = lim === 0 ? 'rear' : 'front'; }
        }
        const xi0 = bi.x, yi0 = bi.y, dxi = si.x - xi0, dyi = si.y - yi0;
        const reachI = Math.abs(dxi) + Math.abs(dyi);
        for (let j = 0; j < n; j++) {
          if (j === i) continue;
          const bj = bodies[j];
          if (bj.inDitch || bi.inDitch) continue;
          if (bj.moving && j < i) continue; // pair handled from the lower index
          const sj = scratch[j];
          const dxj = bj.moving ? sj.x - bj.x : 0, dyj = bj.moving ? sj.y - bj.y : 0;
          const S = bi.r + bj.r;
          const d0x = bj.x - xi0, d0y = bj.y - yi0;
          const reach = S + reachI + Math.abs(dxj) + Math.abs(dyj) + P.CONTACT_TOL;
          if (Math.abs(d0x) > reach || Math.abs(d0y) > reach) continue;
          const ddx = dxj - dxi, ddy = dyj - dyi;
          const C = d0x * d0x + d0y * d0y - S * S;
          let f = -1;
          if (C <= 2 * S * P.CONTACT_TOL) {
            // touching or overlapping: a collision now if approaching
            const rvx = (bj.moving ? bj.vx : 0) - bi.vx, rvy = (bj.moving ? bj.vy : 0) - bi.vy;
            if (d0x * rvx + d0y * rvy < -1e-12) f = 0;
          } else {
            const A = ddx * ddx + ddy * ddy;
            if (A < 1e-24) continue;
            const B = 2 * (d0x * ddx + d0y * ddy);
            if (B >= 0) continue;
            const disc = B * B - 4 * A * C;
            if (disc < 0) continue;
            f = (-B - Math.sqrt(disc)) / (2 * A);
            if (f > 1) f = -1;
          }
          if (f >= 0 && f < fBest) { fBest = f; kind = 1; ei = i; }
        }
      }
      if (kind === 0 || iter > 64) {
        for (let i = 0; i < n; i++) if (!scratch[i].skip) finishMove(bodies[i], scratch[i], tNow, rem, events);
        done = H;
        break;
      }
      iter++;
      // advance everyone to the event time, then resolve it
      const dtE = fBest * rem;
      if (dtE > 0) {
        for (let i = 0; i < n; i++) {
          const b = bodies[i];
          if (!b.moving) continue;
          const s = scratch[i];
          advance(b, dtE, tNow, s, ticks, done + dtE);
          finishMove(b, s, tNow, dtE, events);
        }
      }
      const tE = tNow + dtE;
      if (kind === 2) {
        const b = bodies[ei];
        if (b.moving && !b.inDitch) dropInDitch(b, eEnd, tE, events);
      } else {
        resolveContacts(tE, events);
      }
      done += dtE;
    }
    ticks++;
    // residual-overlap clean-up is only ever needed once something has been struck
    let struckMoving = iter > 0;
    for (let i = 0; i < n && !struckMoving; i++) { const m = bodies[i].mode; if (m === 'slip' || m === 'roll') struckMoving = true; }
    if (struckMoving || sepPending) { separate(); sepPending = struckMoving; }
  }
  let sepPending = false;

  function finishMove(b, s, tNow, dt, events) {
    const xPrev = b.x;
    commit(b, s);
    const hw = geom.W / 2;
    if (Math.abs(xPrev) <= hw && Math.abs(b.x) > hw) {
      const f = (hw - Math.abs(xPrev)) / (Math.abs(b.x) - Math.abs(xPrev));
      events.push({ t: tNow + f * dt, type: 'side', id: b.id });
    }
    if (s.stopAt >= 0) {
      b.moving = false; b.mode = 'rest';
      b.out = Math.abs(b.x) - b.r > hw;
      events.push({ t: tNow + s.stopAt, type: 'stop', id: b.id });
    }
  }

  function dropInDitch(b, end, t, events) {
    b.inDitch = true; b.ditch = end; b.moving = false; b.mode = 'rest'; b.run = null;
    b.vx = b.vy = b.ux = b.uy = 0; b.wobble = 0;
    b.y = end === 'front' ? geom.L + b.r : -b.r;
    // never overlap another ditched body: take the free slot along the ditch nearest to where it entered
    const others = bodies.filter((o) => o !== b && o.inDitch && o.ditch === end);
    const free = (x) => others.every((o) => Math.hypot(x - o.x, b.y - o.y) >= b.r + o.r - 1e-9);
    if (!free(b.x)) {
      const x0 = b.x;
      let best = null;
      for (const o of others) {
        const S = b.r + o.r, dy = b.y - o.y, half = Math.sqrt(Math.max(0, S * S - dy * dy)) + 1e-6;
        for (const c of [o.x - half, o.x + half]) {
          if ((best === null || Math.abs(c - x0) < Math.abs(best - x0)) && free(c)) best = c;
        }
      }
      if (best !== null) b.x = best;
    }
    b.out = Math.abs(b.x) - b.r > geom.W / 2;
    syncRoll(b);
    events.push({ t, type: 'ditch', id: b.id, end });
    events.push({ t, type: 'stop', id: b.id });
  }

  function toStruck(b) {
    if (b.mode === 'clean' || b.mode === 'roll') { b.ux = b.vx; b.uy = b.vy; }
    else if (b.mode === 'rest') { b.vx = b.vy = b.ux = b.uy = 0; }
    b.run = null; b.mode = 'slip'; b.moving = true; b.struck = true; b.out = false;
  }
  function resolveContacts(t, events) {
    const n = bodies.length;
    for (let it = 0; it < 50; it++) {
      let any = false;
      for (let i = 0; i < n; i++) {
        const bi = bodies[i];
        if (bi.inDitch) continue;
        for (let j = i + 1; j < n; j++) {
          const bj = bodies[j];
          if (bj.inDitch || (!bi.moving && !bj.moving)) continue;
          const dx = bj.x - bi.x, dy = bj.y - bi.y, S = bi.r + bj.r;
          if (Math.abs(dx) > S + P.CONTACT_TOL || Math.abs(dy) > S + P.CONTACT_TOL) continue;
          const d = Math.hypot(dx, dy);
          if (d > S + P.CONTACT_TOL || d === 0) continue;
          const nx = dx / d, ny = dy / d;
          const vn = (bi.vx - bj.vx) * nx + (bi.vy - bj.vy) * ny;
          if (vn <= 1e-9) continue;
          toStruck(bi); toStruck(bj);
          pairImpulse(bi, bj, nx, ny, vn);
          // one 'hit' per fresh contact: a sustained push (pair still touching from the previous sub-step) is
          // not reported again unless it is a real re-strike
          const key = bi.id + '|' + bj.id, prev = contactTick[key];
          if ((prev === undefined || ticks - prev > 3 || vn > 0.2) && vn > 1e-4) events.push({ t, type: 'hit', a: bi.id, b: bj.id, speed: vn });
          contactTick[key] = ticks;
          any = true;
        }
      }
      if (!any) break;
    }
    for (const b of bodies) if (b.moving) syncRoll(b);
  }

  function separate() {
    // remove any residual overlap on the green (numerical; never adds velocity).  Clean runs are not moved.
    const n = bodies.length;
    for (let pass = 0; pass < 4; pass++) {
      let any = false;
      for (let i = 0; i < n; i++) {
        const bi = bodies[i];
        if (bi.inDitch) continue;
        for (let j = i + 1; j < n; j++) {
          const bj = bodies[j];
          if (bj.inDitch) continue;
          const dx = bj.x - bi.x, dy = bj.y - bi.y, S = bi.r + bj.r;
          if (Math.abs(dx) >= S || Math.abs(dy) >= S) continue;
          const d2 = dx * dx + dy * dy;
          if (d2 >= S * S) continue;
          const d = Math.sqrt(d2);
          const nx = d > 0 ? dx / d : 1, ny = d > 0 ? dy / d : 0;
          const pen = S - d + 1e-9;
          let wi = bi.mode === 'clean' ? 0 : 1 / bi.m, wj = bj.mode === 'clean' ? 0 : 1 / bj.m;
          if (wi + wj === 0) continue;
          const ci = pen * wi / (wi + wj), cj = pen * wj / (wi + wj);
          bi.x -= nx * ci; bi.y -= ny * ci; bj.x += nx * cj; bj.y += ny * cj;
          any = true;
        }
      }
      if (!any) break;
    }
  }

  // ------------------------------------------------------------------ public stepping
  // Fast path: when every moving body is a clean lone run (a pure function of time) and none of them can reach
  // another body, a ditch line, a side line or its own stop within N ticks, evaluating them once at tick N gives
  // bit-for-bit the same state as N single sub-steps.  safeTicks() returns that N (conservative), or 0.
  function safeTicks() {
    const n = bodies.length, tNow = ticks * H, hw = geom.W / 2;
    let N = Infinity, any = false;
    for (let i = 0; i < n; i++) {
      const b = bodies[i];
      if (!b.moving) continue;
      if (b.mode !== 'clean') return 0;
      any = true;
      const v = Math.sqrt(b.vx * b.vx + b.vy * b.vy) + 1e-9, step = v * H;
      N = Math.min(N, (b.run.tauStop - (ticks - b.run.k0) * H) / H, (geom.L - b.y) / step, b.y / step);
      if (Math.abs(b.x) <= hw) N = Math.min(N, (hw - Math.abs(b.x)) / step);
      for (let j = 0; j < n; j++) {
        if (j === i) continue;
        const o = bodies[j];
        if (o.inDitch) continue;
        const ov = o.moving ? Math.sqrt(o.vx * o.vx + o.vy * o.vy) : 0;
        const gap = Math.sqrt((o.x - b.x) ** 2 + (o.y - b.y) ** 2) - b.r - o.r;
        N = Math.min(N, gap / ((v + ov) * H));
      }
      if (N < 3) return 0;
    }
    return any ? Math.floor(N) - 2 : 0;
  }
  function jump(k) {
    const tT = (ticks + k) * H;
    for (let i = 0; i < bodies.length; i++) {
      const b = bodies[i];
      if (!b.moving) continue;
      const s = scratchFor(i);
      advance(b, 0, tT, s, ticks + k, 0); // clean: evaluates the run at tick ticks + k
      commit(b, s);
    }
    ticks += k;
  }
  function runTicks(count, events, untilRest) {
    // advance `count` sub-steps; with untilRest, stop early once everything is at rest
    let left = count;
    while (left > 0) {
      if (!isMoving()) { if (!untilRest) ticks += left; break; }
      const N = safeTicks();
      if (N >= 2) { const k = Math.min(N, left); jump(k); left -= k; continue; }
      substep(events); left--;
    }
  }
  function step(dt) {
    const events = [];
    acc += dt;
    let k = 0;
    while (acc >= H * (1 - 1e-9)) { acc -= H; k++; }
    if (k) runTicks(k, events);
    return events;
  }
  function settle(maxSeconds = 90) {
    const events = [];
    const start = ticks;
    const maxTicks = Math.ceil(maxSeconds / H);
    runTicks(maxTicks, events, true);
    return { events, time: (ticks - start) * H };
  }

  // ------------------------------------------------------------------ snapshot / restore / clone
  const BODY_KEYS = ['id', 'kind', 'team', 'owner', 'x', 'y', 'vx', 'vy', 'bias', 'biasK', 'moving', 'inDitch', 'ditch', 'out',
    'heading', 'r', 'm', 'ux', 'uy', 'sigma', 'K', 'ki', 'dec', 'mode', 'struck', 'spin', 'lean', 'wobble', 'wob', 'wamp',
    'q0', 'q1', 'q2', 'q3'];
  function snapshot() {
    return {
      v: 1, ticks, acc, greenSpeed, seed, geom: { ...geom }, contactTick: { ...contactTick },
      bodies: bodies.map((b) => {
        const o = {};
        for (const k of BODY_KEYS) o[k] = b[k];
        o.run = b.run ? { ...b.run } : null;
        return o;
      }),
    };
  }
  function restore(snap) {
    ticks = snap.ticks; acc = snap.acc; contactTick = { ...(snap.contactTick || {}) };
    bodies = snap.bodies.map((o) => {
      const b = newBody(o.kind, o.id);
      for (const k of BODY_KEYS) b[k] = o[k];
      b.run = o.run ? { ...o.run } : null;
      syncRoll(b);
      return b;
    });
  }
  function clone() {
    const w = createWorld({ greenSpeed, L: geom.L, W: geom.W, ditchW: geom.ditchW, matY: geom.matY, seed });
    w.restore(JSON.parse(JSON.stringify(snapshot())));
    return w;
  }

  return world;
}

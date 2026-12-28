// The drone, built from simple solids. Each vertex carries its look: colour, metal, roughness.
// It comes in three pieces: the frame, the cover (which lifts off) and one rotor (drawn four times).

export const T = (x, y, z) => [1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1];
export const Rx = a => { const c = Math.cos(a), s = Math.sin(a); return [1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]; };
export const Ry = a => { const c = Math.cos(a), s = Math.sin(a); return [c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]; };
export const Rz = a => { const c = Math.cos(a), s = Math.sin(a); return [c,s,0,0, -s,c,0,0, 0,0,1,0, 0,0,0,1]; };
export function mul(...ms) {
  return ms.reduce((a, b) => {
    const o = new Array(16);
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++)
      o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
    return o;
  });
}
export const point = (m, [x, y, z]) => [m[0]*x+m[4]*y+m[8]*z+m[12], m[1]*x+m[5]*y+m[9]*z+m[13], m[2]*x+m[6]*y+m[10]*z+m[14]];

const hex = h => [16, 8, 0].map(s => (((h >> s) & 255) / 255) ** 2.2);
const mat = (color, metal, rough) => [...hex(color), metal, rough];
const M = {
  shell:  mat(0xf4f6f7, 0, .32),
  carbon: mat(0x16202b, 0, .42),
  yellow: mat(0xffb400, 0, .3),
  dark:   mat(0x1b2631, 0, .25),
  glass:  mat(0x05090f, 0, .05),
  steel:  mat(0xb9c2ca, 1, .28),
  copper: mat(0xc77b45, 1, .35),
  alu:    mat(0xc9d0d6, 1, .35),
  pcb:    mat(0x0f5b46, 0, .45),
  chip:   mat(0x15181c, 0, .5),
  solder: mat(0xc8ccd0, 1, .3),
};

class Batch {
  constructor() { this.v = []; this.i = []; this.n = 0; }
  add(mesh, m, look) {
    for (let k = 0; k < mesh.p.length; k++) {
      const [x, y, z] = point(m, mesh.p[k]), n = mesh.n[k];
      this.v.push(x, y, z,
        m[0]*n[0]+m[4]*n[1]+m[8]*n[2], m[1]*n[0]+m[5]*n[1]+m[9]*n[2], m[2]*n[0]+m[6]*n[1]+m[10]*n[2],
        ...look);
    }
    for (const q of mesh.i) this.i.push(q + this.n);
    this.n += mesh.p.length;
    return this;
  }
  done() { return { vertices: new Float32Array(this.v), indices: new Uint32Array(this.i) }; }
}

// Make every triangle face the way its normals point.
function finish(p, n, tri) {
  const i = [];
  for (let k = 0; k < tri.length; k += 3) {
    const [a, b, c] = [tri[k], tri[k+1], tri[k+2]], A = p[a], B = p[b], C = p[c];
    const u = B.map((v, j) => v - A[j]), w = C.map((v, j) => v - A[j]);
    const g = [u[1]*w[2]-u[2]*w[1], u[2]*w[0]-u[0]*w[2], u[0]*w[1]-u[1]*w[0]];
    if (Math.hypot(...g) < 1e-12) continue;
    const s = g.reduce((t, v, j) => t + v * (n[a][j] + n[b][j] + n[c][j]), 0);
    s >= 0 ? i.push(a, b, c) : i.push(a, c, b);
  }
  return { p, n, i };
}

function roundedBox(w, h, d, r, steps = 4) {
  const half = [w/2, h/2, d/2], p = [], n = [], tri = [];
  r = Math.min(r, ...half);
  const line = H => {
    const inner = H - r, a = [];
    for (let k = steps; k >= 0; k--) a.push(-(inner + r * Math.tan(k / steps * Math.PI / 4)));
    for (let k = 0; k <= steps; k++) a.push(inner + r * Math.tan(k / steps * Math.PI / 4));
    return a;
  };
  for (let ax = 0; ax < 3; ax++) for (const s of [-1, 1]) {
    const U = (ax+1) % 3, V = (ax+2) % 3, us = line(half[U]), vs = line(half[V]), base = p.length;
    for (const u of us) for (const v of vs) {
      const q = []; q[ax] = s * half[ax]; q[U] = u; q[V] = v;
      const c = q.map((x, j) => Math.max(-(half[j]-r), Math.min(half[j]-r, x)));
      const e = q.map((x, j) => x - c[j]), l = Math.hypot(...e) || 1, m = e.map(x => x / l);
      p.push(c.map((x, j) => x + m[j] * r)); n.push(m);
    }
    const W = vs.length;
    for (let a = 0; a < us.length-1; a++) for (let b = 0; b < W-1; b++) {
      const o = base + a*W + b; tri.push(o, o+1, o+W, o+1, o+W+1, o+W);
    }
  }
  return finish(p, n, tri);
}

function box(w, h, d) {
  const p = [], n = [], tri = [], half = [w/2, h/2, d/2];
  for (let ax = 0; ax < 3; ax++) for (const s of [-1, 1]) {
    const U = (ax+1)%3, V = (ax+2)%3, o = p.length;
    for (const [a, b] of [[-1,-1],[1,-1],[1,1],[-1,1]]) {
      const q = []; q[ax] = s*half[ax]; q[U] = a*half[U]; q[V] = b*half[V]; p.push(q);
      const m = [0,0,0]; m[ax] = s; n.push(m);
    }
    tri.push(o, o+1, o+2, o, o+2, o+3);
  }
  return finish(p, n, tri);
}

// Spin a profile of [radius, height] points around the y axis. Start and end at radius 0.
function lathe(profile, seg = 32) {
  const p = [], n = [], tri = [];
  for (let k = 0; k < profile.length-1; k++) {
    const [r0, y0] = profile[k], [r1, y1] = profile[k+1], l = Math.hypot(r1-r0, y1-y0) || 1;
    const nr = (y1-y0)/l, ny = -(r1-r0)/l, base = p.length;
    for (let s = 0; s <= seg; s++) {
      const a = s === seg ? 0 : s / seg * 2 * Math.PI, c = Math.cos(a), z = Math.sin(a);
      p.push([r0*c, y0, r0*z], [r1*c, y1, r1*z]); n.push([nr*c, ny, nr*z], [nr*c, ny, nr*z]);
    }
    for (let s = 0; s < seg; s++) { const o = base + s*2; tri.push(o, o+1, o+2, o+1, o+3, o+2); }
  }
  return finish(p, n, tri);
}
const cyl = (r, h, seg = 32, bevel = Math.min(r, h) * .12) =>
  lathe([[0,-h/2],[r-bevel,-h/2],[r,-h/2+bevel],[r,h/2-bevel],[r-bevel,h/2],[0,h/2]], seg);

function ring(R, r, seg = 72, sides = 12) {
  const p = [], n = [], tri = [];
  for (let a = 0; a <= seg; a++) for (let b = 0; b <= sides; b++) {
    const u = (a % seg)/seg*2*Math.PI, v = (b % sides)/sides*2*Math.PI, m = [Math.cos(v)*Math.cos(u), Math.sin(v), Math.cos(v)*Math.sin(u)];
    n.push(m); p.push([R*Math.cos(u)+r*m[0], r*m[1], R*Math.sin(u)+r*m[2]]);
  }
  for (let a = 0; a < seg; a++) for (let b = 0; b < sides; b++) { const o = a*(sides+1)+b; tri.push(o, o+1, o+sides+1, o+1, o+sides+2, o+sides+1); }
  return finish(p, n, tri);
}

function blade(length, steps = 14, sides = 12) {
  const p = [], n = [], tri = [];
  for (let a = 0; a <= steps; a++) {
    const t = a/steps, x = .05 + t*length;
    const chord = (.055 + .075*Math.sin(Math.PI*Math.min(1, t*1.25+.05)**.8)) * (t > .93 ? .55 : 1), thick = .017*(1-.6*t);
    const tw = .62 - .42*t, c = Math.cos(tw), s = Math.sin(tw), sweep = -.05*t*t;
    for (let b = 0; b <= sides; b++) {
      const f = (b % sides)/sides*2*Math.PI, z = Math.cos(f)*chord, y = Math.sin(f)*thick;
      let nz = Math.cos(f)/chord, ny = Math.sin(f)/thick; const l = Math.hypot(nz, ny); nz /= l; ny /= l;
      p.push([x, y*c + z*s, z*c - y*s + sweep]); n.push([0, ny*c + nz*s, nz*c - ny*s]);
    }
  }
  const W = sides+1;
  for (let a = 0; a < steps; a++) for (let b = 0; b < sides; b++) { const o = a*W+b; tri.push(o, o+1, o+W, o+1, o+W+1, o+W); }
  for (const [row, d] of [[0, -1], [steps, 1]]) {
    const o = p.length;
    for (let b = 0; b < sides; b++) { p.push(p[row*W+b]); n.push([d, 0, 0]); }
    for (let b = 1; b < sides-1; b++) tri.push(o, o+b, o+b+1);
  }
  return finish(p, n, tri);
}

const ARM = 1.72, GUARD = .93;
export const rotors = [1, 3, 5, 7].map((k, j) => ({
  at: [ARM*Math.cos(k*Math.PI/4), .3, ARM*Math.sin(k*Math.PI/4)], spin: j % 2 ? 1 : -1,
}));

// Labels. `cover` parts move with the cover; `inside` parts can only be seen when it is off.
export const parts = [
  { at: [[0, .5, -.1]], cover: true, name: 'Lidar', text: 'Maps the space and finds the position without GPS' },
  { at: [[0, -.03, .95]], name: 'Camera', text: 'Lets the AI detect and segment what is ahead' },
  { at: [[0, .06, .05]], inside: true, name: 'Flight computer', text: 'Plans the route and runs the flight code' },
  { at: rotors.map(r => [r.at[0], .2, r.at[2]]), name: 'Rotor', text: 'Four of them, each inside a guard ring' },
];

export function buildCover() {
  const b = new Batch();
  b.add(roundedBox(1.12, .44, 1.5, .19, 6), T(0,0,0), M.shell);
  b.add(roundedBox(1.135, .055, 1.515, .027, 3), T(0,-.06,0), M.yellow);
  for (const x of [-.4, .4]) for (const z of [-.56, .56]) b.add(cyl(.045, .025, 16), T(x, .222, z), M.steel);
  b.add(cyl(.3, .07, 48), T(0,.255,-.1), M.carbon);
  b.add(cyl(.265, .3, 56, .025), T(0,.44,-.1), M.glass);
  b.add(cyl(.275, .045, 56), T(0,.6,-.1), M.shell);
  return b.done();
}

export function buildFrame() {
  const b = new Batch();

  // Flight computer: board, chips, small parts
  const board = T(0, .03, .06);
  b.add(box(.78, .02, .98), board, M.pcb);
  for (const [x, z, s] of [[-.12, .12, .34], [.22, -.2, .2], [-.2, -.28, .2]]) {
    b.add(box(s, .045, s), mul(board, T(x, .034, z)), M.chip);
    b.add(box(s*.6, .008, s*.6), mul(board, T(x, .06, z)), M.alu);
  }
  for (let k = 0; k < 9; k++) {
    b.add(box(.03, .02, .016), mul(board, T(.33, .02, -.36+k*.085)), M.solder);
    b.add(box(.03, .02, .016), mul(board, T(-.34, .02, -.4+k*.09)), M.solder);
  }
  for (const z of [.3, .4]) b.add(cyl(.035, .08, 16), mul(board, T(.22, .05, z)), M.alu);
  b.add(box(.3, .07, .08), mul(board, T(0, .045, -.45)), M.steel);
  for (const x of [-.36, .36]) for (const z of [-.45, .45]) b.add(cyl(.022, .3, 12), mul(board, T(x, -.12, z)), M.copper);

  // Tray and battery below it
  b.add(roundedBox(.98, .06, 1.3, .03, 3), T(0, -.2, 0), M.carbon);
  b.add(roundedBox(.92, .32, 1.02, .08, 4), T(0, -.41, -.05), M.dark);

  // Camera in front
  const grow = [1.45,0,0,0, 0,1.45,0,0, 0,0,1.45,0, 0,-.03,.8,1];
  const cam = (mesh, z, material, turn = true) => b.add(mesh, mul(grow, T(0, 0, z), ...(turn ? [Rx(Math.PI/2)] : [])), material);
  cam(roundedBox(.36, .26, .24, .07, 5), 0, M.dark, false);
  cam(cyl(.1, .13, 40), .15, M.alu);
  cam(ring(.09, .013, 40, 10), .215, M.yellow);
  cam(lathe([[0,-.02],[.078,-.02],[.078,0],[.055,.018],[.03,.027],[0,.03]], 36), .2, M.glass);

  // Arms, motors and guards
  for (const { at } of rotors) {
    const a = Math.atan2(at[2], at[0]), from = .3, len = ARM - from;
    b.add(cyl(.075, len, 24), mul(Ry(-a), T(from+len/2, 0, 0), Rz(Math.PI/2)), M.carbon);
    const base = T(at[0], 0, at[2]);
    b.add(cyl(.17, .09, 36), mul(base, T(0, -.02, 0)), M.carbon);
    b.add(cyl(.2, .2, 44, .02), mul(base, T(0, .13, 0)), M.yellow);
    b.add(cyl(.022, .2, 14), mul(base, T(0, .27, 0)), M.steel);
    for (const [y, r] of [[.46, .026], [.06, .034]]) b.add(ring(GUARD, r), mul(base, T(0, y, 0)), M.shell);
    for (let k = 0; k < 8; k++) b.add(cyl(.013, .4, 8), mul(base, Ry(k*Math.PI/4 + a), T(GUARD, .26, 0)), M.carbon);
    for (let k = 0; k < 3; k++) {
      const h = GUARD - .14;
      b.add(cyl(.017, h, 10), mul(base, Ry(-a + Math.PI/3 + k*2*Math.PI/3), T(.14+h/2, .02, 0), Rz(Math.PI/2)), M.carbon);
    }
  }
  return b.done();
}

export function buildRotor() {
  const b = new Batch(), wing = blade(.76);
  for (let k = 0; k < 3; k++) b.add(wing, Ry(k*2*Math.PI/3), M.dark);
  b.add(cyl(.075, .07, 28), T(0,0,0), M.dark).add(cyl(.035, .05, 20), T(0,.05,0), M.steel);
  return b.done();
}

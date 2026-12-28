// A drone that explores a cave it has never seen. No drawing here, only the cave, the lidar and the brain.
// The drone never looks at the real cave: it plans only on `known`, the map its own lidar has built.

export const CELL = .4, NX = 140, NZ = 100, CUT = 3.1, MAX_POINTS = 260000;
const N = NX * NZ, VOXEL = .14, VX = Math.ceil(NX*CELL/VOXEL), VZ = Math.ceil(NZ*CELL/VOXEL), VY = Math.ceil((CUT+.4)/VOXEL);
const UNKNOWN = 0, FREE = 1, WALL = 2;
const FLY = 1.4, SPEED = 4.2, PUSH = 7, RANGE = 12;
const cell = (x, z) => Math.max(0, Math.min(NZ-1, z/CELL | 0)) * NX + Math.max(0, Math.min(NX-1, x/CELL | 0));
const centre = i => [(i % NX + .5) * CELL, ((i / NX | 0) + .5) * CELL];

function random(seed) {
  return () => { seed = seed + 0x6D2B79F5 | 0; let t = Math.imul(seed ^ seed >>> 15, 1 | seed); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
}

/* The real cave ---------------------------------------------------------- */
function dig(seed) {
  const w = NX/2, h = NZ/2;
  for (;; seed++) {
    const rnd = random(seed);
    let rock = Uint8Array.from({ length: w*h }, () => rnd() < .455 ? 1 : 0);
    const at = (x, z) => x < 2 || z < 2 || x >= w-2 || z >= h-2 ? 1 : rock[z*w+x];
    for (let pass = 0; pass < 6; pass++) {
      const next = new Uint8Array(w*h);
      for (let z = 0; z < h; z++) for (let x = 0; x < w; x++) {
        let near = 0, far = 0;
        for (let b = -2; b <= 2; b++) for (let a = -2; a <= 2; a++) { const r = at(x+a, z+b); far += r; if (Math.abs(a) < 2 && Math.abs(b) < 2) near += r; }
        next[z*w+x] = near >= 5 || (pass < 3 && far <= 3) ? 1 : 0;
      }
      rock = next;
    }
    // Keep the largest cavern, fill the others.
    const group = new Int32Array(w*h).fill(-1); let best = -1, size = 0;
    for (let s = 0; s < w*h; s++) if (!rock[s] && group[s] < 0) {
      const queue = [s]; group[s] = s;
      for (let q = 0; q < queue.length; q++) for (const d of [1, -1, w, -w]) { const n = queue[q]+d; if (!rock[n] && group[n] < 0) { group[n] = s; queue.push(n); } }
      if (queue.length > size) { size = queue.length; best = s; }
    }
    if (size < w*h*.42 || size > w*h*.62) continue;
    const solid = new Float32Array(N);
    const open = (x, z) => x < 0 || z < 0 || x >= w || z >= h ? 1 : group[z*w+x] === best ? 0 : 1;
    for (let z = 0; z < NZ; z++) for (let x = 0; x < NX; x++) {
      let sum = 0, weight = 0; const u = x/2 - .25, v = z/2 - .25;
      for (let b = Math.floor(v)-1; b <= Math.floor(v)+2; b++) for (let a = Math.floor(u)-1; a <= Math.floor(u)+2; a++) {
        const k = Math.max(0, 1.7 - Math.hypot(a-u, b-v)); sum += k*open(a, b); weight += k;
      }
      solid[z*NX+x] = sum/weight;
    }
    return { solid, room: distance(solid, s => s > .4), rnd };
  }
}

// Distance in metres from every cell to the nearest one that passes the test.
function distance(grid, test) {
  const d = new Float32Array(N).fill(1e3), D = CELL*Math.SQRT2;
  for (let i = 0; i < N; i++) if (test(grid[i])) d[i] = 0;
  const sweep = (from, to, step) => {
    for (let z = from[1]; z !== to[1]; z += step) for (let x = from[0]; x !== to[0]; x += step) {
      const i = z*NX+x, a = x-step >= 0 && x-step < NX, b = z-step >= 0 && z-step < NZ, c = x+step >= 0 && x+step < NX;
      if (a) d[i] = Math.min(d[i], d[i-step]+CELL);
      if (b) d[i] = Math.min(d[i], d[i-step*NX]+CELL);
      if (a && b) d[i] = Math.min(d[i], d[i-step*NX-step]+D);
      if (b && c) d[i] = Math.min(d[i], d[i-step*NX+step]+D);
    }
  };
  sweep([0, 0], [NX, NZ], 1); sweep([NX-1, NZ-1], [-1, -1], -1);
  return d;
}

const floor = (x, z) => .12 + .1*Math.sin(x*.9)*Math.cos(z*.7) + .05*Math.sin(x*2.7+z*2.1);

export class Flight {
  constructor(seed) {
    Object.assign(this, dig(seed));
    this.known = new Uint8Array(N); this.done = new Uint8Array(N); this.voxels = new Uint8Array(VX*VY*VZ);
    this.points = new Float32Array(MAX_POINTS*4); this.count = 0;
    this.time = 0; this.flown = 0; this.mapped = 0; this.angle = 0; this.think = 0; this.wait = 0;
    this.path = []; this.target = null; this.mode = 'explore';
    this.total = 0; for (const s of this.solid) if (s < .4) this.total++;
    // Start where there is plenty of room, near the middle.
    let best = -1e9;
    for (let i = 0; i < N; i++) { const [x, z] = centre(i), s = Math.min(this.room[i], 2.4)*8 - Math.hypot(x-NX*CELL/2, z-NZ*CELL/2); if (s > best) { best = s; [this.x, this.z] = [x, z]; } }
    this.y = FLY; this.vx = this.vz = this.tiltX = this.tiltZ = 0; this.heading = 0;
    for (let k = 0; k < 12; k++) this.scan();
  }

  isRock(x, y, z) {
    const u = x/CELL-.5, v = z/CELL-.5, a = Math.floor(u), b = Math.floor(v);
    if (a < 0 || b < 0 || a >= NX-1 || b >= NZ-1) return true;
    const i = b*NX+a, s = this.solid, p = u-a, q = v-b;
    const f = (s[i]*(1-p)+s[i+1]*p)*(1-q) + (s[i+NX]*(1-p)+s[i+NX+1]*p)*q;
    return f + .06*Math.sin(x*2.3+y*1.9)*Math.sin(z*2.6-y*1.4) + .02*y*y > .5;
  }

  // Lidar ---------------------------------------------------------------- 
  scan() {
    const { x, y, z, rnd, known } = this;
    for (let k = 0; k < this.beams; k++) {
      this.angle += 2.399963; const a = this.angle + rnd()*.02, dx = Math.cos(a), dz = Math.sin(a);
      // One level ray keeps the flat map that the drone plans on.
      for (let t = .2; t < RANGE; t += .2) {
        const px = x+dx*t, pz = z+dz*t, i = cell(px, pz);
        if (this.isRock(px, y, pz)) { known[i] = WALL; break; }
        if (known[i] === UNKNOWN) { known[i] = FREE; this.mapped++; }
      }
      // The others draw the 3D picture.
      for (let c = 0; c < 18; c++) {
        const e = -.72 + (c + rnd())*.059, h = Math.cos(e); this.ray(x, y, z, dx*h, Math.sin(e), dz*h);
      }
    }
  }
  ray(x, y, z, dx, dy, dz) {
    for (let t = .3; t < RANGE;) {
      const px = x+dx*t, py = y+dy*t, pz = z+dz*t;
      if (py > CUT) return;
      if (py < floor(px, pz) || this.isRock(px, py, pz)) return this.addPoint(px, py, pz);
      t += Math.max(.09, (this.room[cell(px, pz)] - 1.3) * .8);
      if (dy < 0) t = Math.min(t, Math.max(t-1, (floor(px, pz)-y)/dy + .02));
    }
  }
  addPoint(x, y, z) {
    const v = ((z/VOXEL|0)*VY + Math.max(0, y/VOXEL|0))*VX + (x/VOXEL|0);
    if (this.voxels[v] || this.count >= MAX_POINTS) return;
    this.voxels[v] = 1;
    this.points.set([x, y, z, this.time], this.count++ * 4);
  }

  // Planning --------------------------------------------------------------- 
  // Cheapest way from the drone to every cell it can reach on its own map.
  spread(throughUnknown) {
    const { known } = this, wall = distance(known, k => k === WALL), cost = new Float64Array(N).fill(1e9), from = new Int32Array(N).fill(-1);
    const heap = [], keys = [], start = cell(this.x, this.z);
    const push = (i, c) => { let k = heap.length; while (k > 0) { const p = k-1 >> 1; if (keys[p] <= c) break; heap[k] = heap[p]; keys[k] = keys[p]; k = p; } heap[k] = i; keys[k] = c; };
    const pop = () => {
      const top = heap[0], i = heap.pop(), c = keys.pop(), n = heap.length; let k = 0;
      if (n) { for (;;) { let q = 2*k+1; if (q >= n) break; if (q+1 < n && keys[q+1] < keys[q]) q++; if (keys[q] >= c) break; heap[k] = heap[q]; keys[k] = keys[q]; k = q; } heap[k] = i; keys[k] = c; }
      return top;
    };
    cost[start] = 0; push(start, 0);
    while (heap.length) {
      const c = keys[0], i = pop(); if (c > cost[i]) continue;
      const x = i % NX, z = i / NX | 0;
      for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) {
        if (!a && !b || x+a < 1 || z+b < 1 || x+a > NX-2 || z+b > NZ-2) continue;
        const n = i + b*NX + a, k = known[n];
        if (k === WALL || k === UNKNOWN && !throughUnknown || wall[n] < .5 && wall[n] <= wall[i]) continue;
        const next = c + (a && b ? 1.414 : 1) * CELL * (1 + Math.max(0, 1.7-wall[n])*2.2 + (k === UNKNOWN ? .5 : 0));
        if (next < cost[n]) { cost[n] = next; from[n] = i; push(n, next); }
      }
    }
    return { cost, from };
  }
  route(from, end) {
    const cells = []; for (let i = end; i >= 0; i = from[i]) cells.push(centre(i));
    cells.reverse(); cells[0] = [this.x, this.z];
    return cells.map((p, k) => { // round the corners
      if (!k || k === cells.length-1) return p;
      let x = 0, z = 0, n = 0; const r = Math.min(3, k, cells.length-1-k);
      for (let j = k-r; j <= k+r; j++) { x += cells[j][0]; z += cells[j][1]; n++; } return [x/n, z/n];
    });
  }

  plan() {
    const { done } = this;
    if (this.target) {
      const { cost, from } = this.spread(this.time < this.patience); // later on, only ways it knows
      let end = cell(...this.target), near = 1e9;
      if (cost[end] > 1e8) { const t = this.target; for (let i = 0; i < N; i++) if (cost[i] < 1e8) { const [x, z] = centre(i), d = Math.hypot(x-t[0], z-t[1]); if (d < near) { near = d; end = i; } } }
      this.path = this.route(from, end); return;
    }
    let { cost, from } = this.spread(false), end = this.edge(cost);
    if (end < 0 && this.retries-- > 0) { done.fill(0); ({ cost, from } = this.spread(true)); end = this.edge(cost); } // look again, less strictly
    if (end >= 0) this.mode = 'explore';
    if (end < 0) { // nothing new left: keep flying over the finished map
      this.mode = 'finished';
      const open = []; for (let i = 0; i < N; i++) if (cost[i] < 1e8 && cost[i] > 8) open.push(i);
      if (!open.length) return; end = open[this.rnd()*open.length | 0];
    }
    this.goal = end; this.path = this.route(from, end);
  }

  // The best place to go next: an open cell at the edge of the unknown, near and straight ahead.
  edge(cost) {
    const { known, done } = this; let best = 1e9, end = -1;
    for (let i = NX+1; i < N-NX-1; i++) {
      if (known[i] !== FREE || done[i] || cost[i] > 1e8 || cost[i] < .6) continue;
      let gap = 0; for (const d of [1, -1, NX, -NX, NX+1, NX-1, -NX+1, -NX-1]) if (known[i+d] === UNKNOWN) gap++;
      if (gap < 2) continue;
      const [x, z] = centre(i), turn = 1 - ((x-this.x)*this.vx + (z-this.z)*this.vz) / (Math.hypot(x-this.x, z-this.z)*Math.hypot(this.vx, this.vz) + .01);
      const score = cost[i] + turn*2.5 - gap*.25;
      if (score < best) { best = score; end = i; }
    }
    return end;
  }

  goTo(x, z) { this.target = [Math.max(1, Math.min(NX*CELL-1, x)), Math.max(1, Math.min(NZ*CELL-1, z))]; this.mode = 'going'; this.wait = 0;
    this.patience = this.time + 6 + Math.hypot(x-this.x, z-this.z)*.8; this.plan();
  }

  // Flight ------------------------------------------------------------------- 
  step(dt) {
    this.time += dt; this.think -= dt;
    this.scan();
    if (this.wait > 0 && (this.wait -= dt) <= 0) { this.target = null; this.mode = 'explore'; this.path = []; }
    const last = this.path.at(-1), left = last ? Math.hypot(last[0]-this.x, last[1]-this.z) : 0;
    if (this.target && !this.wait && last && left < .35 && Math.hypot(this.vx, this.vz) < .6) {
      this.mode = Math.hypot(this.target[0]-this.x, this.target[1]-this.z) < .9 ? 'arrived' : 'blocked'; this.wait = 4;
    }
    if (!this.target && this.mode !== 'finished' && this.goal >= 0) {
      let gap = false; for (const d of [1, -1, NX, -NX, NX+1, NX-1, -NX+1, -NX-1]) gap ||= this.known[this.goal+d] === UNKNOWN;
      if (left < .5 && gap) this.done[this.goal] = 1;   // seen from here, and there is no way on
      if (left < .5 || !gap) this.path = [];
    }
    if (!this.wait && (this.mode === 'finished' ? left < 1 : this.think <= 0 || !this.path.length)) { this.plan(); this.think = .5; }
    this.follow(dt);
  }
  follow(dt) {
    let wx = 0, wz = 0;
    if (this.path.length) {
      let k = 0, near = 1e9; this.path.forEach(([x, z], j) => { const d = Math.hypot(x-this.x, z-this.z); if (d < near) { near = d; k = j; } });
      let left = 0; for (let j = k; j < this.path.length-1; j++) left += Math.hypot(this.path[j+1][0]-this.path[j][0], this.path[j+1][1]-this.path[j][1]);
      let aim = k, run = 0; while (aim < this.path.length-1 && run < 1.1) { run += Math.hypot(this.path[aim+1][0]-this.path[aim][0], this.path[aim+1][1]-this.path[aim][1]); aim++; }
      this.path.splice(0, Math.max(0, k-1));
      const p = this.path[aim - Math.max(0, k-1)], dx = p[0]-this.x, dz = p[1]-this.z, d = Math.hypot(dx, dz) || 1;
      const speed = Math.min(SPEED, 1.2 + this.clear*1.6, Math.sqrt(2*2.2*left) , d*3);
      wx = dx/d*speed; wz = dz/d*speed;
    }
    let ax = (wx-this.vx)*5, az = (wz-this.vz)*5; const a = Math.hypot(ax, az); if (a > PUSH) { ax *= PUSH/a; az *= PUSH/a; }
    if (this.clear < 1) { const push = (1-this.clear)*16; ax -= this.toRock[0]*push; az -= this.toRock[1]*push; } // keep off the wall
    this.vx += ax*dt; this.vz += az*dt;
    this.x += this.vx*dt; this.z += this.vz*dt; this.flown += Math.hypot(this.vx, this.vz)*dt;
    this.y = FLY + Math.sin(this.time*1.4)*.05;
    const ease = 1 - Math.exp(-dt*7); this.tiltX += (ax*.05-this.tiltX)*ease; this.tiltZ += (az*.05-this.tiltZ)*ease;
    if (Math.hypot(this.vx, this.vz) > .4) { let turn = Math.atan2(this.vx, this.vz)-this.heading; turn = Math.atan2(Math.sin(turn), Math.cos(turn)); this.heading += turn*(1-Math.exp(-dt*4)); }
    this.clear = this.nearest();
  }
  nearest() { // shortest of 16 level lidar rays
    let d = 6; for (let k = 0; k < 16; k++) { const a = k*Math.PI/8, c = Math.cos(a), s = Math.sin(a); for (let t = .1; t < d; t += .1) if (this.isRock(this.x+c*t, this.y, this.z+s*t)) { d = t; this.toRock = [c, s]; break; } }
    return d;
  }
  clear = 3; goal = -1; beams = 26; patience = 0; retries = 6; toRock = [0, 0];
}

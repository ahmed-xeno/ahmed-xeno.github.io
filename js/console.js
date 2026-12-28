// Draws the live cave: the lidar points, the planned path and the drone. The flight itself is in cave.js.
import { motion, onMotion } from './page.js';
import { Flight, CELL, NX, NZ, MAX_POINTS } from './cave.js';
import { T, Rx, Ry, Rz, mul, rotors, buildFrame, buildCover, buildRotor } from './drone.js';

const $ = s => document.querySelector(s);
const box = $('.console'), canvas = $('.world'), map = $('.map'), pen = map.getContext('2d');
const gl = canvas.getContext('webgl2', { antialias: true, alpha: false, powerPreference: 'high-performance' });
const SEEDS = [1, 3, 2, 5, 6], STEP = 1/60, TILT = .92, FOCAL = 2.1, SIZE = .46;
let round = 0;
if (gl) start(); else document.body.classList.add('no-webgl');

function start() {
  const cloud = program(`#version 300 es
    layout(location=0) in vec4 aPoint; uniform mat4 uView, uProj; uniform vec3 uDrone; uniform float uTime, uSize; out vec3 vColor;
    vec3 ramp(float h) {
      vec3 a = vec3(.05,.13,.36), b = vec3(.05,.42,.86), c = vec3(.18,.82,.82), d = vec3(.9,.98,.95);
      return h < .12 ? mix(a, b, h/.12*.45) : h < .5 ? mix(mix(a, b, .45), c, (h-.12)/.38) : mix(c, d, (h-.5)/.5);
    }
    void main() {
      vec4 e = uView * vec4(aPoint.xyz, 1.); gl_Position = uProj * e;
      float age = uTime - aPoint.w, d = distance(aPoint.xz, uDrone.xz);
      vColor = ramp(clamp(aPoint.y / 3.1, 0., 1.)) * (.42 + .75 * exp(-d*d/70.));
      vColor += vec3(1.,.8,.35) * exp(-age*3.5) * .8;
      gl_PointSize = clamp(uSize / -e.z, 1., 9.) * (1. + .5*exp(-age*5.));
    }`, `#version 300 es
    precision mediump float; in vec3 vColor; out vec4 color; void main() { color = vec4(vColor, 1.); }`);
  const dots = program(`#version 300 es
    layout(location=0) in vec4 aPoint; uniform mat4 uView, uProj; uniform float uSize; out float vAlpha;
    void main() { vec4 e = uView * vec4(aPoint.xyz, 1.); gl_Position = uProj * e; vAlpha = aPoint.w; gl_PointSize = clamp(uSize / -e.z, 2., 26.); }`, `#version 300 es
    precision mediump float; in float vAlpha; out vec4 color;
    void main() { float r = length(gl_PointCoord - .5) * 2.; if (r > 1.) discard; color = vec4(vec3(1.,.76,.1), 1.) * vAlpha * smoothstep(1., .7, r); }`);
  const solid = program(`#version 300 es
    layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNormal; layout(location=2) in vec3 aColor; layout(location=3) in vec2 aFinish;
    uniform mat4 uModel, uView, uProj; out vec3 vNormal, vColor, vEye; flat out vec2 vFinish;
    void main() { vec4 e = uView * uModel * vec4(aPos, 1.); vEye = e.xyz; vNormal = mat3(uView) * mat3(uModel) * aNormal; vColor = aColor; vFinish = aFinish; gl_Position = uProj * e; }`, `#version 300 es
    precision highp float; in vec3 vNormal, vColor, vEye; flat in vec2 vFinish; out vec4 color;
    void main() {
      vec3 n = normalize(gl_FrontFacing ? vNormal : -vNormal), v = normalize(-vEye), l = normalize(vec3(-.45,.8,.5));
      float nl = max(dot(n, l), 0.), s = pow(max(dot(n, normalize(l+v)), 0.), mix(90., 8., vFinish.y));
      vec3 c = vColor * (vec3(.2,.26,.34) + vec3(1.05,1.,.94)*nl + vec3(.1,.35,.5)*pow(1.-max(dot(n,v),0.), 3.)) + mix(vec3(.25), vColor, vFinish.x)*s;
      color = vec4(pow(c / (1. + max(max(c.r, max(c.g, c.b)) - .85, 0.)), vec3(1./2.2)), 1.);
    }`);

  function program(vs, fs) {
    const p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
      const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      gl.attachShader(p, s);
    }
    gl.linkProgram(p);
    const u = {}; for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) { const { name } = gl.getActiveUniform(p, i); u[name] = gl.getUniformLocation(p, name); }
    return { p, u };
  }
  function upload({ vertices, indices }) {
    const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    let offset = 0; [3, 3, 3, 2].forEach((size, k) => { gl.enableVertexAttribArray(k); gl.vertexAttribPointer(k, size, gl.FLOAT, false, 44, offset); offset += size*4; });
    gl.bindVertexArray(null); return { vao, count: indices.length };
  }
  function points(floats) {
    const vao = gl.createVertexArray(), buffer = gl.createBuffer(); gl.bindVertexArray(vao); gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, floats*4, gl.DYNAMIC_DRAW); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null); return { vao, buffer };
  }
  const frame = upload(buildFrame()), cover = upload(buildCover()), rotor = upload(buildRotor());
  const cloudPoints = points(MAX_POINTS*4), pathPoints = points(4096), trail = new Float32Array(4096);

  /* A new cave ------------------------------------------------------------ */
  let flight, sent, eye;
  function open() {
    flight = new Flight(SEEDS[round++ % SEEDS.length] + (round > SEEDS.length ? round*97 : 0)); sent = 0;
    for (let k = 0; k < 60*9; k++) flight.step(STEP);        // the first nine seconds have already happened
    eye = { x: flight.x, z: flight.z }; dirty = true; report(true);
  }

  /* Camera ------------------------------------------------------------------ */
  let W, H, quality = 1, dirty = true, yaw = .5, shift, far;
  function layout() {
    W = canvas.clientWidth; H = canvas.clientHeight;
    const ratio = Math.min(devicePixelRatio || 1, 2) * quality;
    canvas.width = Math.round(W*ratio); canvas.height = Math.round(H*ratio);
    const wide = W > H; shift = wide ? [.16, -.06] : [0, .02]; far = wide ? 19.5 : 25; dirty = true;
  }
  const view = () => mul(T(0, 0, -far), Rx(TILT), Ry(yaw), T(-eye.x, -.8, -eye.z));
  const projection = () => { const f = FOCAL*Math.max(1, Math.min(1.15, H/W)), n = 1, z = 90; return [f*H/W, 0, 0, 0, 0, f, 0, 0, -shift[0], -shift[1], (z+n)/(n-z), -1, 0, 0, 2*z*n/(n-z), 0]; };
  function ground(px, py) { // from a place on the screen to a place on the cave floor
    const p = projection(), x = (px/W*2-1 + p[8]) / p[0], y = (1-py/H*2 + p[9]) / p[5], v = view();
    const dir = [0, 1, 2].map(k => v[k*4]*x + v[k*4+1]*y - v[k*4+2]), at = [0, 1, 2].map(k => -(v[k*4]*v[12] + v[k*4+1]*v[13] + v[k*4+2]*v[14]));
    const t = (.3 - at[1]) / dir[1]; return t > 0 ? [at[0]+dir[0]*t, at[2]+dir[2]*t] : null;
  }

  /* Sending the drone ---------------------------------------------------------- */
  function send(place) { if (place) { flight.goTo(...place); if (!motion.on) $('#motion').click(); report(true); } }
  let hold = null;
  canvas.addEventListener('pointerdown', e => { hold = { x: e.clientX, y: e.clientY, yaw, moved: false }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => { if (!hold) return; const d = e.clientX-hold.x; if (Math.abs(d) > 7) hold.moved = true; if (hold.moved) { yaw = hold.yaw + d*.006; dirty = true; } });
  canvas.addEventListener('pointercancel', () => { hold = null; });
  canvas.addEventListener('pointerup', e => {
    if (hold && !hold.moved && Math.abs(e.clientY-hold.y) < 9) { const r = canvas.getBoundingClientRect(); send(ground(e.clientX-r.left, e.clientY-r.top)); }
    hold = null;
  });
  canvas.addEventListener('keydown', e => {
    const move = { ArrowUp: [0, -1], ArrowDown: [0, 1], ArrowLeft: [-1, 0], ArrowRight: [1, 0] }[e.key]; if (!move) return;
    e.preventDefault(); const c = Math.cos(yaw), s = Math.sin(yaw);
    send([flight.x + (move[0]*c + move[1]*-s)*5, flight.z + (move[0]*s + move[1]*c)*5]);
  });
  map.addEventListener('click', e => { const r = map.getBoundingClientRect(); send([(e.clientX-r.left)/r.width*NX*CELL, (e.clientY-r.top)/r.height*NZ*CELL]); });
  $('#new-cave').addEventListener('click', open);

  /* The panel -------------------------------------------------------------------- */
  const small = new OffscreenCanvas(NX, NZ), smallPen = small.getContext('2d'), image = smallPen.createImageData(NX, NZ), pixels = new Uint32Array(image.data.buffer), shades = [0, 0xff4a2c16, 0xffcec442]; // unknown, free, rock
  const words = { explore: 'Exploring on its own', going: 'Flying to your spot', arrived: 'Arrived', blocked: 'Rock in the way, this is as close as it gets', finished: 'Everything it can reach is mapped' };
  const number = new Intl.NumberFormat('en');
  let told = 0;
  function report(now) {
    if (!now && performance.now()-told < 160) return; told = performance.now();
    const set = (s, text) => { const e = $(s); if (e.textContent !== text) e.textContent = text; };
    set('#status', words[flight.mode]); set('#mapped', Math.min(100, Math.round(flight.mapped/flight.total*100)) + ' %');
    set('#points', number.format(flight.count)); set('#flown', Math.round(flight.flown) + ' m'); set('#rock', flight.clear.toFixed(1) + ' m');
    for (let i = 0; i < NX*NZ; i++) pixels[i] = shades[flight.known[i]];
    smallPen.putImageData(image, 0, 0);
    const s = map.width/NX; pen.clearRect(0, 0, map.width, map.height); pen.imageSmoothingEnabled = false; pen.drawImage(small, 0, 0, map.width, map.height);
    pen.strokeStyle = pen.fillStyle = '#ffc21a'; pen.lineWidth = 2.5; pen.beginPath(); flight.path.forEach(([x, z], k) => pen[k ? 'lineTo' : 'moveTo'](x/CELL*s, z/CELL*s)); pen.stroke();
    pen.beginPath(); pen.arc(flight.x/CELL*s, flight.z/CELL*s, 7, 0, 7); pen.fill();
  }

  /* Frame --------------------------------------------------------------------------- */
  let last = 0, owed = 0, slow = 0, seen = true;
  new IntersectionObserver(([e]) => { seen = e.isIntersecting; }).observe(box);
  onMotion(() => { dirty = true; });
  function tick(t) {
    requestAnimationFrame(tick);
    const gap = t-last; last = t; if (!seen) return;
    if (motion.on) {
      owed = Math.min(owed + gap/1000, .05);
      while (owed >= STEP) { flight.step(STEP); owed -= STEP; }
      const k = 1 - Math.exp(-Math.min(gap, 60)/1000*1.6); eye.x += (flight.x-eye.x)*k; eye.z += (flight.z-eye.z)*k;
      if (!hold) yaw += Math.min(gap, 60)*.00002;
      slow = gap > 30 && gap < 400 ? slow+1 : Math.max(0, slow-.5);
      if (slow > 50 && quality > .5) { quality *= .72; flight.beams = Math.max(10, flight.beams*.6 | 0); slow = 0; layout(); }
      report();
    } else if (!dirty) return;
    dirty = false; draw();
  }
  function draw() {
    const v = view(), p = projection(), scale = canvas.height/2*p[5];
    if (sent !== flight.count) { gl.bindBuffer(gl.ARRAY_BUFFER, cloudPoints.buffer); gl.bufferSubData(gl.ARRAY_BUFFER, sent*16, flight.points, sent*4, (flight.count-sent)*4); sent = flight.count; }
    const use = ({ p: prog, u }) => { gl.useProgram(prog); gl.uniformMatrix4fv(u.uView, false, v); gl.uniformMatrix4fv(u.uProj, false, p); };
    gl.viewport(0, 0, canvas.width, canvas.height); gl.clearColor(0, 0, 0, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.enable(gl.DEPTH_TEST);

    use(cloud); gl.uniform3f(cloud.u.uDrone, flight.x, flight.y, flight.z); gl.uniform1f(cloud.u.uTime, flight.time); gl.uniform1f(cloud.u.uSize, scale*.07);
    gl.bindVertexArray(cloudPoints.vao); gl.drawArrays(gl.POINTS, 0, flight.count);

    // The path as dots half a metre apart, and a ring on the visitor's spot.
    let n = 0, run = 0; const put = (x, y, z, a) => { if (n < 1000) trail.set([x, y, z, a], n++*4); };
    for (let k = 1; k < flight.path.length; k++) {
      const [a, b] = flight.path[k-1], [c, d] = flight.path[k], l = Math.hypot(c-a, d-b);
      for (run += l; run >= .5; run -= .5) { const f = 1-(run-.5)/l; if (f >= 0 && Math.hypot(a+(c-a)*f-flight.x, b+(d-b)*f-flight.z) > .9) put(a+(c-a)*f, .5, b+(d-b)*f, 1); }
    }
    if (flight.target) for (let k = 0; k < 48; k++) { const a = k*Math.PI/24, r = .9 + .18*Math.sin(flight.time*4); put(flight.target[0]+Math.cos(a)*r, .5, flight.target[1]+Math.sin(a)*r, 1); }
    gl.bindBuffer(gl.ARRAY_BUFFER, pathPoints.buffer); gl.bufferSubData(gl.ARRAY_BUFFER, 0, trail, 0, n*4);
    gl.disable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    use(dots); gl.uniform1f(dots.u.uSize, scale*.17); gl.bindVertexArray(pathPoints.vao); gl.drawArrays(gl.POINTS, 0, n);
    gl.disable(gl.BLEND); gl.enable(gl.DEPTH_TEST); gl.clear(gl.DEPTH_BUFFER_BIT);

    use(solid);
    const body = mul(T(flight.x, flight.y, flight.z), Rx(flight.tiltZ), Rz(-flight.tiltX), Ry(flight.heading), [SIZE,0,0,0, 0,SIZE,0,0, 0,0,SIZE,0, 0,0,0,1]);
    const piece = (mesh, m) => { gl.uniformMatrix4fv(solid.u.uModel, false, m); gl.bindVertexArray(mesh.vao); gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_INT, 0); };
    piece(frame, body); piece(cover, body);
    for (const r of rotors) piece(rotor, mul(body, T(...r.at), Ry(r.spin*(flight.time*38 + r.at[0]))));
  }

  canvas.addEventListener('webglcontextlost', () => document.body.classList.add('no-webgl'));
  addEventListener('resize', layout);
  layout(); open();
  requestAnimationFrame(t => { last = t; tick(t); });
}

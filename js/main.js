import { motion, onMotion } from './page.js';
import { T, Rx, Ry, Rz, mul, point, parts, rotors, buildFrame, buildCover, buildRotor } from './drone.js';

const $ = s => document.querySelector(s);
const journey = $('.journey'), wrap = $('.stage-wrap'), canvas = $('.stage'), label = $('.part');
const sections = [...document.querySelectorAll('[data-pose]')];
const reduced = matchMedia('(prefers-reduced-motion: reduce)');

// How the drone stands on each screen: yaw, pitch, zoom, how far the cover is lifted.
const poses = {
  front:  [.55, .46, 1, 0],
  lidar:  [.5, .36, 1.02, 0],
  camera: [-.1, .24, 1.1, 0],
  open:   [.4, .6, .92, 1],
};
const CAMERA = 13, LIFT = 1.3;

const gl = canvas.getContext('webgl2', { antialias: true, alpha: true, premultipliedAlpha: true });
if (gl) start(); else noDrone();
function noDrone() { document.body.classList.add('no-webgl'); }

function start() {
  /* Shaders --------------------------------------------------------- */
  const visible = program(`#version 300 es
    layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNormal; layout(location=2) in vec3 aColor; layout(location=3) in vec2 aFinish;
    uniform mat4 uModel, uView, uProj, uLight;
    out vec3 vWorld, vNormal, vColor, vShadow; flat out vec2 vFinish;
    void main() {
      vec4 w = uModel * vec4(aPos, 1.);
      vWorld = w.xyz; vNormal = mat3(uModel) * aNormal; vColor = aColor; vFinish = aFinish;
      vShadow = (uLight * w).xyz * .5 + .5;
      gl_Position = uProj * uView * w;
    }`, `#version 300 es
    precision highp float; precision highp sampler2DShadow;
    in vec3 vWorld, vNormal, vColor, vShadow; flat in vec2 vFinish;
    uniform vec3 uCamera, uSun; uniform sampler2DShadow uShadow; out vec4 color;
    vec3 room(vec3 d, float rough) {                       // studio: pale walls and two soft lamps
      vec3 c = mix(vec3(.16,.2,.25), vec3(.62,.7,.78), smoothstep(-.7, .8, d.y));
      float soft = mix(.04, .5, rough);
      c += vec3(2.6,2.5,2.4) * smoothstep(.8-soft, .8+soft, dot(d, normalize(vec3(-.55,.75,.45)))) * mix(1., .4, rough);
      c += vec3(.7,.85,1.)  * smoothstep(.86-soft, .86+soft, dot(d, normalize(vec3(.9,.25,.3)))) * mix(1., .4, rough);
      return c;
    }
    void main() {
      vec3 n = normalize(gl_FrontFacing ? vNormal : -vNormal), v = normalize(uCamera - vWorld), h = normalize(v + uSun);
      float nl = max(dot(n, uSun), 0.), nv = max(dot(n, v), 1e-3), nh = max(dot(n, h), 0.), metal = vFinish.x, rough = vFinish.y;
      float lit = 0.;
      for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++)
        lit += texture(uShadow, vShadow + vec3(vec2(x, y) * .0011, -.0035 - .004*(1.-nl)));
      lit /= 9.;
      vec3 f0 = mix(vec3(.04), vColor, metal), f = f0 + (max(vec3(1.-rough), f0) - f0) * pow(1.-nv, 5.);
      float a = rough*rough, d = a*a / (3.1416 * pow(nh*nh*(a*a-1.)+1., 2.));
      vec3 ambient = mix(vec3(.3,.35,.41), vec3(.62,.67,.72), n.y*.5+.5) * mix(.72, 1., lit);
      vec3 c = vColor * (1.-metal) * (ambient + vec3(1.02,1.,.96) * nl * lit * .95);
      c += room(reflect(-v, n), rough) * f * mix(.55, 1., lit);
      c += f * min(d * nl * lit * .25, 4.);
      c = c / (1. + max(max(c.r, max(c.g, c.b)) - .8, 0.));
      color = vec4(pow(c, vec3(1./2.2)), 1.);
    }`);

  const depth = program(`#version 300 es
    layout(location=0) in vec3 aPos; uniform mat4 uModel, uLight; void main() { gl_Position = uLight * uModel * vec4(aPos, 1.); }`,
    `#version 300 es
    precision mediump float; void main() {}`);

  function program(vs, fs) {
    const p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, src); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      gl.attachShader(p, s);
    }
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    const u = {};
    for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) {
      const { name } = gl.getActiveUniform(p, i); u[name] = gl.getUniformLocation(p, name);
    }
    return { p, u };
  }

  /* Model ------------------------------------------------------------ */
  function upload({ vertices, indices }) {
    const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    let offset = 0;
    [3, 3, 3, 2].forEach((size, k) => { gl.enableVertexAttribArray(k); gl.vertexAttribPointer(k, size, gl.FLOAT, false, 44, offset); offset += size * 4; });
    gl.bindVertexArray(null);
    return { vao, count: indices.length };
  }
  const frame = upload(buildFrame()), cover = upload(buildCover()), rotor = upload(buildRotor());

  /* Shadow map -------------------------------------------------------- */
  const SHADOW = 1536, shadowTexture = gl.createTexture(), shadowBuffer = gl.createFramebuffer();
  gl.bindTexture(gl.TEXTURE_2D, shadowTexture);
  gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, SHADOW, SHADOW);
  for (const [k, v] of [[gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE], [gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL], [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]])
    gl.texParameteri(gl.TEXTURE_2D, k, v);
  gl.bindFramebuffer(gl.FRAMEBUFFER, shadowBuffer);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, shadowTexture, 0);
  gl.drawBuffers([gl.NONE]); gl.readBuffer(gl.NONE);

  const unit = v => { const l = Math.hypot(...v); return v.map(x => x / l); };
  const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  const sun = unit([-.5, 1, .55]), right = unit(cross([0, 0, -1], sun)), up = cross(sun, right), R = 3.4;
  const light = [right[0]/R, up[0]/R, -sun[0]/4, 0, right[1]/R, up[1]/R, -sun[1]/4, 0, right[2]/R, up[2]/R, -sun[2]/4, 0, 0, 0, 0, 1];

  /* Layout ------------------------------------------------------------ */
  let W, H, dpr, slots, quality = 1, dirty = true;
  function layout() {
    const o = wrap.getBoundingClientRect();
    W = o.width; H = o.height;
    dpr = Math.min(devicePixelRatio || 1, 2) * quality;
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    slots = ['.slot-hero', '.slot-side'].map(s => {
      const r = $(s).getBoundingClientRect();
      return { x: r.left - o.left + r.width/2, y: r.top - o.top + r.height/2, scale: Math.min(r.width / 5.5, r.height / 3.4) };
    });
    dirty = true;
  }

  /* Interaction -------------------------------------------------------- */
  const pointer = { x: 0, y: 0, active: false };
  let moving = motion.on, active = null;
  const track = e => Object.assign(pointer, { x: e.clientX, y: e.clientY, active: !e.target.closest?.('.bar, a, button') });
  addEventListener('pointermove', track, { passive: true });
  addEventListener('pointerdown', track, { passive: true });
  document.documentElement.addEventListener('pointerleave', () => { pointer.active = false; });
  onMotion(on => { moving = on; dirty = true; });

  /* Frame --------------------------------------------------------------- */
  const now = { yaw: poses.front[0] - .9, pitch: poses.front[1], zoom: 1, lift: 0, x: 0, y: 0, scale: 0 };
  let clock = 0, last = 0, slow = 0;
  const currentSection = () => sections.findLast(s => s.getBoundingClientRect().top <= H * .5) || sections[0];

  function tick(t) {
    requestAnimationFrame(tick);
    const gap = t - last, dt = Math.min(gap / 1000, .05); last = t;
    const box = wrap.getBoundingClientRect();
    if (box.bottom < -20) return;                          // the drone is off screen
    if (moving) clock += dt;

    // Drop the resolution once or twice if this device cannot keep up.
    slow = gap > 34 && gap < 400 ? slow + 1 : Math.max(0, slow - .5);
    if (slow > 45 && quality > .5) { quality *= .72; slow = 0; layout(); }

    const section = currentSection(), first = section === sections[0];
    if (section !== active) { active = section; journey.style.backgroundColor = section.dataset.bg; }

    // The drone flies to its place for this screen and turns towards the pointer.
    const k = reduced.matches ? 1 : 1 - Math.exp(-dt * 3.2);
    const slot = slots[first ? 0 : 1], pose = poses[section.dataset.pose];
    const lean = pointer.active && moving ? [(pointer.x - now.x) / W, (pointer.y - box.top - now.y) / H] : [0, 0];
    now.yaw += (pose[0] + Math.sin(clock * .35) * (first ? .4 : .16) + lean[0] * 1.1 - now.yaw) * k;
    now.pitch += (pose[1] + lean[1] * .5 - now.pitch) * k;
    now.zoom += (pose[2] - now.zoom) * k;
    now.lift += (pose[3] - now.lift) * k;
    if (!now.scale) Object.assign(now, slot);
    const drift = slot.x - now.x;
    now.x += drift * k; now.y += (slot.y - now.y) * k; now.scale += (slot.scale - now.scale) * k;

    const bank = Math.max(-.35, Math.min(.35, -drift / W * 1.4)), bob = Math.sin(clock * 1.3) * .035;
    const view = mul(T(0, 0, -CAMERA), Rx(now.pitch)), model = mul(T(0, bob - now.lift * .45, 0), Rz(bank), Ry(now.yaw)), f = now.scale * now.zoom * CAMERA;
    const near = 6, far = 22;
    const proj = [2*f/W, 0, 0, 0, 0, 2*f/H, 0, 0, 1 - 2*now.x/W, 2*now.y/H - 1, (far+near)/(near-far), -1, 0, 0, 2*far*near/(near-far), 0];

    showLabel(box, p => { const e = point(mul(view, model), p); return [now.x + f*e[0]/-e[2], now.y - f*e[1]/-e[2]]; });

    const state = [now.yaw, now.pitch, now.zoom, now.lift, now.x, now.y].map(v => v.toFixed(3)).join();
    if (!moving && !dirty && state === tick.state) return;
    tick.state = state; dirty = false;
    draw(view, model, proj);
  }

  function showLabel(box, screen) {
    let best = null, near = now.scale * .55, spot;
    if (pointer.active) for (const p of parts) if (!p.inside || now.lift > .7) for (const a of p.at) {
      const s = screen(p.cover ? [a[0], a[1] + now.lift * LIFT, a[2]] : a), d = Math.hypot(s[0] - pointer.x, s[1] - pointer.y + box.top);
      if (d < near) { near = d; best = p; spot = s; }
    }
    label.classList.toggle('on', !!best);
    if (!best) return;
    if (label.firstElementChild.textContent !== best.name) { label.firstElementChild.textContent = best.name; label.lastElementChild.textContent = best.text; }
    const w = label.offsetWidth, h = label.offsetHeight, gap = now.scale * .5;
    const x = Math.max(12, Math.min(W - w - 12, spot[0] - w/2)), y = spot[1] + gap + h > H - 8 ? spot[1] - gap - h : spot[1] + gap;
    label.style.transform = `translate(${x}px, ${y}px)`;
  }

  function drawModel({ u }, model) {
    const piece = (mesh, m) => { gl.uniformMatrix4fv(u.uModel, false, m); gl.bindVertexArray(mesh.vao); gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_INT, 0); };
    piece(frame, model);
    piece(cover, mul(model, T(0, now.lift * LIFT, 0)));
    for (const r of rotors) piece(rotor, mul(model, T(...r.at), Ry(r.spin * (clock * 7 + r.at[0]))));
  }

  function draw(view, model, proj) {
    gl.enable(gl.DEPTH_TEST);
    gl.bindFramebuffer(gl.FRAMEBUFFER, shadowBuffer); gl.viewport(0, 0, SHADOW, SHADOW); gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.useProgram(depth.p); gl.uniformMatrix4fv(depth.u.uLight, false, light); drawModel(depth, model);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, canvas.width, canvas.height); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.useProgram(visible.p);
    const { u } = visible;
    gl.uniformMatrix4fv(u.uView, false, view); gl.uniformMatrix4fv(u.uProj, false, proj); gl.uniformMatrix4fv(u.uLight, false, light);
    gl.uniform3f(u.uCamera, 0, CAMERA * Math.sin(now.pitch), CAMERA * Math.cos(now.pitch)); gl.uniform3fv(u.uSun, sun);
    gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, shadowTexture); gl.uniform1i(u.uShadow, 0);
    drawModel(visible, model);
  }

  canvas.addEventListener('webglcontextlost', noDrone);
  addEventListener('resize', layout);
  layout();
  requestAnimationFrame(t => { last = t; tick(t); });
}

// Everything on the page except the drone: motion switch, bar, project videos, the turning hand.
const reduced = matchMedia('(prefers-reduced-motion: reduce)');
const button = document.querySelector('#motion'), listeners = [];
export const motion = { on: !reduced.matches };
export const onMotion = f => listeners.push(f);

function setMotion(on) {
  motion.on = on;
  button.textContent = on ? 'Pause motion' : 'Play motion';
  listeners.forEach(f => f(on));
}
button.addEventListener('click', () => setMotion(!motion.on));
reduced.addEventListener('change', e => setMotion(!e.matches));

/* Bar: takes the colours of the screen behind it, so text never slides under it */
const bar = document.querySelector('.bar'), screens = [...document.querySelectorAll('[data-bar]')];
function updateBar() {
  const now = screens.findLast(s => { const r = s.getBoundingClientRect(); return r.top <= 40 && r.bottom > 40; }) || screens[0];
  bar.classList.toggle('on-dark', now.dataset.bar === 'dark');
  bar.classList.toggle('past-hero', now !== screens[0]);
  bar.style.backgroundColor = getComputedStyle(now).backgroundColor;
}
addEventListener('scroll', updateBar, { passive: true });
updateBar();

/* Project videos play only while they are on screen ------------------- */
const videos = new Set();
const watch = new IntersectionObserver(entries => {
  for (const { target, isIntersecting } of entries) {
    isIntersecting ? videos.add(target) : videos.delete(target);
    isIntersecting && motion.on ? target.play().catch(() => {}) : target.pause();
  }
}, { rootMargin: '10% 0px' });
document.querySelectorAll('video').forEach(v => watch.observe(v));
onMotion(on => videos.forEach(v => on ? v.play().catch(() => {}) : v.pause()));

/* The hand: 48 simulated X-rays, one every 7.5 degrees ---------------- */
const hand = document.querySelector('.hand'), pen = hand.getContext('2d'), COUNT = 48;
const frames = [];
let angle = 0, shown = -1, held = null, turned = false, visible = false, last = 0;

function show() {
  const k = ((Math.round(angle) % COUNT) + COUNT) % COUNT, image = frames[k];
  if (k === shown || !image?.complete || !image.naturalWidth) return;
  pen.drawImage(image, 0, 0, hand.width, hand.height);
  shown = k;
  hand.setAttribute('aria-valuenow', Math.round(k * 360 / COUNT));
}
function load() {
  for (let k = 0; k < COUNT; k++) {
    frames[k] = new Image();
    frames[k].onload = show;
    frames[k].src = `media/hand/${String(k).padStart(2, '0')}.webp`;
  }
}
new IntersectionObserver(([e]) => {
  visible = e.isIntersecting;
  if (visible && !frames.length) load();
  if (visible) requestAnimationFrame(t => { last = t; turn(t); });
}, { rootMargin: '60% 0px' }).observe(hand);

function turn(t) {
  if (!visible) return;
  if (motion.on && !turned) angle += Math.min(t - last, 60) * .0055;
  last = t; show();
  requestAnimationFrame(turn);
}
hand.addEventListener('pointerdown', e => { held = { x: e.clientX, angle }; turned = true; hand.setPointerCapture(e.pointerId); });
hand.addEventListener('pointermove', e => { if (held) angle = held.angle + (e.clientX - held.x) / hand.clientWidth * COUNT * .8; });
for (const end of ['pointerup', 'pointercancel']) hand.addEventListener(end, () => { held = null; });
hand.addEventListener('keydown', e => {
  const step = { ArrowRight: 1, ArrowUp: 1, ArrowLeft: -1, ArrowDown: -1 }[e.key];
  if (step) { e.preventDefault(); turned = true; angle += step; }
});

setMotion(motion.on);

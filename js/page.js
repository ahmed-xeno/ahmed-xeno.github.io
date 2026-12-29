// Everything on the page except the live cave: motion switch, menu, project videos, the turning hand.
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

/* Menu: marks the section on screen; opens and closes on a phone ------- */
const menu = document.querySelector('#menu'), rail = document.querySelector('.rail');
const links = [...document.querySelectorAll('.rail nav a')], targets = links.map(a => document.querySelector(a.hash));
function open(on) { menu.setAttribute('aria-expanded', on); menu.textContent = on ? 'Close' : 'Menu'; rail.classList.toggle('open', on); }
menu.addEventListener('click', () => open(menu.getAttribute('aria-expanded') !== 'true'));
rail.addEventListener('click', e => { if (e.target.closest('a')) open(false); });
addEventListener('keydown', e => { if (e.key === 'Escape' && rail.classList.contains('open')) { open(false); menu.focus(); } });
function mark() {
  const k = Math.max(0, targets.findLastIndex(s => s.getBoundingClientRect().top <= innerHeight*.45));
  rail.classList.toggle('past-name', scrollY > innerHeight*.2);
  links.forEach((a, j) => j === k ? a.setAttribute('aria-current', 'true') : a.removeAttribute('aria-current'));
}
addEventListener('scroll', mark, { passive: true });
mark();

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

/* The xis.ai film: silent until asked, silent again once it is off screen */
const film = document.querySelector('#film'), sound = document.querySelector('#sound');
function loud(on) { film.muted = !on; film.controls = on; sound.hidden = on; }
sound.addEventListener('click', () => { loud(true); film.currentTime = 0; film.play().catch(() => loud(false)); film.focus(); });
new IntersectionObserver(([e]) => { if (!e.isIntersecting && sound.hidden) loud(false); }).observe(film);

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

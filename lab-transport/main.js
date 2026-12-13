import { DOF } from '../bin-picking/kinematics.js';
import { DEFAULT_FRICTION, FRICTION_RANGE, SAMPLE_DT } from './planner-core.js';
import { CUP } from './liquid.js';
import { createScene } from './scene.js';
import { plot } from './plot.js';

const $ = id => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const modes = { protected: 'Jerk + friction', jointOnly: 'Joint limits' };
const modesButtons = [...document.querySelectorAll('[data-mode]')];
const seconds = value => `${value.toFixed(2)} s`;
const millilitres = value => `${value.toFixed(2)} mL`;
const RELEASE_TIME = 0.18;
const volumePerMetre = Math.PI * CUP.radius ** 2 * 1e6;
const friction = $('friction');
[friction.min, friction.max] = FRICTION_RANGE;
friction.value = DEFAULT_FRICTION;
$('friction-value').value = friction.value;

let scene, profiles, mode = 'protected', time = 0, playing = false;
let id = 0, debounce, busy = false, requestedFriction, lastRender;
let backingCharts;

const cycleTime = profile => profile.carry.duration + RELEASE_TIME + profile.empty.duration;

function togglePlay(play) {
  playing = play;
  const button = $('play');
  button.title = play ? 'Pause' : 'Play';
  button.setAttribute('aria-label', button.title);
  button.querySelector('use').setAttribute('href', play ? '#icon-pause' : '#icon-play');
}

function requestPlan() {
  if (busy) return;
  requestedFriction = Number(friction.value);
  busy = true;
  $('status').textContent = 'Planning the transfer…';
  worker.postMessage({ id: ++id, friction: requestedFriction });
}

friction.addEventListener('input', () => {
  $('friction-value').value = friction.value;
  clearTimeout(debounce);
  debounce = setTimeout(requestPlan, 140);
});

function selectMode(selected) {
  const old = profiles?.[mode];
  const next = profiles?.[selected];
  if (old && next && old !== next) {
    if (time <= old.carry.duration) time = time / old.carry.duration * next.carry.duration;
    else {
      const afterCarry = time - old.carry.duration;
      const emptyTime = Math.max(0, afterCarry - RELEASE_TIME);
      time = next.carry.duration + Math.min(RELEASE_TIME, afterCarry) + emptyTime / old.empty.duration * next.empty.duration;
    }
  }
  mode = selected;
  for (const button of modesButtons) button.setAttribute('aria-pressed', button.dataset.mode === mode);
  $('active-mode').textContent = modes[mode];
  if (next) $('scrub').max = cycleTime(next);
  backingCharts = undefined;
  lastRender = undefined;
}
for (const button of modesButtons) button.addEventListener('click', () => selectMode(button.dataset.mode));

worker.onmessage = ({ data }) => {
  if (data.id !== id) return;
  busy = false;
  if (Number(friction.value) !== requestedFriction) { requestPlan(); return; }
  if (data.error) { $('status').textContent = data.error; return; }
  profiles = data.profiles;
  scene?.setDockPoses(profiles.protected.carry.q.subarray(0, DOF), profiles.protected.carry.q.subarray(-DOF));
  $('safe-time').textContent = seconds(profiles.protected.carry.duration);
  $('fast-time').textContent = seconds(profiles.jointOnly.carry.duration);
  $('safe-spill').textContent = millilitres(profiles.protected.carry.liquid.spilledMl);
  $('fast-spill').textContent = millilitres(profiles.jointOnly.carry.liquid.spilledMl);
  $('status').textContent = 'Both profiles follow the same path. The tray friction and tool jerk limits relax after delivery.';
  $('scrub').disabled = $('play').disabled = false;
  togglePlay(false);
  time = 0;
  selectMode(mode);
};
worker.onerror = event => { $('status').textContent = event.message || 'The planner worker could not start.'; };

const max = values => values.reduce((a, b) => Math.max(a, b), 0);
function makeCharts(carry) {
  const theme = getComputedStyle(document.documentElement);
  const color = key => theme.getPropertyValue(key).trim();
  const range = Math.max(...Object.keys(modes).flatMap(key => [max(profiles[key].carry.planar), max(profiles[key].carry.limit)]));
  const spill = Math.max(...Object.keys(modes).map(key => profiles[key].carry.liquid.spilledMl));
  return [
    plot($('acceleration'), carry, Math.max(3, 3 * Math.ceil(range / 3)), [
      { color: '--series-vegam', values: carry.planar }, { color: '--return', values: carry.limit, dashed: true },
    ], color),
    plot($('liquid'), carry, Math.max(0.30, 0.15 * Math.ceil(spill / 0.15)), [
      { color: '--series-vegam', values: carry.liquid.depth.map(depth => (CUP.fillDepth - depth) * volumePerMetre) },
    ], color),
  ];
}

function showFrame() {
  const profile = profiles[mode];
  const { carry, empty } = profile;
  const isCarrying = time <= carry.duration;
  const releasing = !isCarrying && time < carry.duration + RELEASE_TIME;
  const afterCarry = Math.max(0, time - carry.duration);
  const move = isCarrying ? carry : empty;
  const local = isCarrying ? time : Math.max(0, afterCarry - RELEASE_TIME);
  const i = Math.min(move.t.length - 1, Math.round(local / SAMPLE_DT));
  const q = move.q.subarray(i * DOF, (i + 1) * DOF);
  const liquidAt = isCarrying ? i : carry.t.length - 1;
  const settling = Math.exp(-12 * afterCarry);
  scene?.setFrame(q, isCarrying ? null : carry.q.subarray(-DOF), carry.liquid.depth[liquidAt],
    carry.liquid.tilt[liquidAt * 2] * settling, carry.liquid.tilt[liquidAt * 2 + 1] * settling,
    Math.min(1, afterCarry / RELEASE_TIME));
  $('robot-state').textContent = isCarrying ? 'Rack to analyzer' : releasing ? 'Release rack' : 'Return empty';
  $('lamp').classList.toggle('active', !isCarrying);
  $('elapsed').textContent = `${time.toFixed(2)} / ${seconds(cycleTime(profile))}`;
  $('scrub').value = time;
  backingCharts ??= makeCharts(carry);
  backingCharts.forEach(plot => plot(Math.min(time, carry.duration)));
  lastRender = time;
}

function invalidateCharts() { backingCharts = undefined; lastRender = undefined; }
new ResizeObserver(invalidateCharts).observe($('plots'));
window.addEventListener('themechange', invalidateCharts);
const inspect = $('inspect-rack');
$('view').addEventListener('click', () => {
  inspect.setAttribute('aria-pressed', 'false');
  scene?.resetView();
});
inspect.addEventListener('click', () => {
  if (!scene) return;
  const zoom = inspect.getAttribute('aria-pressed') !== 'true';
  inspect.setAttribute('aria-pressed', zoom);
  if (zoom) scene.inspectRack();
  else scene.resetView();
});
$('scrub').addEventListener('input', event => { togglePlay(false); time = Number(event.target.value); });
$('play').addEventListener('click', () => {
  if (time >= cycleTime(profiles[mode])) time = 0;
  togglePlay(!playing);
});

let previous = performance.now();
function frame(now) {
  if (playing && profiles) {
    const end = cycleTime(profiles[mode]);
    time = Math.min(end, time + (now - previous) / 1000);
    if (time === end) togglePlay(false);
  }
  previous = now;
  if (profiles && time !== lastRender) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}
createScene($('scene')).then(view => {
  scene = view;
  if (profiles) scene.setDockPoses(profiles.protected.carry.q.subarray(0, DOF), profiles.protected.carry.q.subarray(-DOF));
  lastRender = undefined;
}).catch(error => {
  const p = document.createElement('p');
  p.className = 'scene-error';
  p.textContent = `3D cell unavailable. ${error.message}`;
  $('viewport').append(p);
});
requestPlan();
requestAnimationFrame(frame);

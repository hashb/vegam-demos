import { plot } from '../lab-transport/plot.js';
import { DEFAULT_CUE, EXPOSURE, PIXEL_LIMIT, SAMPLE_DT } from './cell.js';
import { createScene } from './scene.js';

const $ = id => document.getElementById(id);
const worker = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
const events = [...document.querySelectorAll('[data-event]')];
const seconds = t => t.toFixed(2) + ' s';
const style = getComputedStyle(document.documentElement);
const theme = key => style.getPropertyValue(key).trim();
let scene, take, chart, time = 0, previous = performance.now(), displayed;
let requestId = 0, debounce, playing = false;

function setPlaying(value) {
  playing = value;
  const button = $('play');
  button.title = value ? 'Pause' : 'Play';
  button.setAttribute('aria-label', button.title);
  button.querySelector('use').setAttribute('href', value ? '#icon-pause' : '#icon-play');
}

function requestTake() {
  $('status').textContent = 'Planning the camera move…';
  worker.postMessage({ id: ++requestId, cue: Number($('cue').value) });
}

function seek(value) {
  setPlaying(false);
  time = value;
  displayed = undefined;
}
function mark(name, value) {
  $('event-track').style.setProperty(name, 100 * value / take.duration + '%');
}
worker.onmessage = ({ data }) => {
  if (data.id !== requestId) return;
  if (data.error) { $('status').textContent = data.error; return; }
  take = data.take;
  $('status').textContent = take.feasible
    ? 'The camera reaches the hero pose at ' + seconds(take.splash) + '.'
    : 'The requested cue is too early. Previewing the minimum feasible take.';
  for (const key of ['minimum', 'release', 'flash']) $(key).textContent = seconds(take[key]);
  $('scrub').max = take.duration;
  $('play').disabled = $('scrub').disabled = $('restart').disabled = false;
  events.forEach(button => { button.disabled = false; });
  mark('--release', take.release);
  mark('--fall', take.splash - take.release);
  mark('--flash', take.flash);
  chart = undefined;
  seek(take.splash);
};
worker.onerror = event => { $('status').textContent = event.message || 'The planner could not start.'; };

const cue = $('cue');
cue.value = DEFAULT_CUE;
$('cue-value').value = seconds(DEFAULT_CUE);
cue.addEventListener('input', () => {
  $('cue-value').value = seconds(Number(cue.value));
  clearTimeout(debounce);
  debounce = setTimeout(requestTake, 120);
});
$('scrub').addEventListener('input', event => seek(Number(event.target.value)));
$('restart').addEventListener('click', () => { seek(0); setPlaying(true); });
events.forEach(button => button.addEventListener('click', () => seek(take[button.dataset.event])));
$('play').addEventListener('click', () => {
  if (time >= take.duration) time = 0;
  setPlaying(!playing);
});
$('view').addEventListener('click', () => scene?.setView());
$('blur').addEventListener('change', () => { displayed = undefined; });
function resize() { chart = undefined; displayed = undefined; }
new ResizeObserver(resize).observe($('plots'));
window.addEventListener('themechange', resize);

function showFrame() {
  const i = Math.min(take.t.length - 2, Math.floor(time / SAMPLE_DT));
  const u = Math.max(0, Math.min(1, (time - take.t[i]) / (take.t[i + 1] - take.t[i])));
  const q = take.q.subarray(6 * i, 6 * i + 6).map((angle, j) => angle + u * (take.q[6 * (i + 1) + j] - angle));
  const sample = u < 0.5 ? i : i + 1;
  const exposure = $('blur').checked ? EXPOSURE : 0;
  scene?.setFrame(q, time, take, exposure, take.drift.subarray(2 * sample, 2 * sample + 2));
  const phase = time < take.release ? 'Approach' : time < take.splash ? 'Drop' :
    time < take.splash + 0.09 ? 'Splash and flash' : time < take.splash + 0.27 ? 'Splash' : 'Follow-through';
  $('shot-caption').textContent = phase + ' · ' + (take.motion[sample] * EXPOSURE).toFixed(2) + ' px';
  $('elapsed').textContent = time.toFixed(2) + ' / ' + seconds(take.duration);
  $('scrub').value = time;
  mark('--cursor', time);
  chart ??= plot($('blur-plot'), take, PIXEL_LIMIT * EXPOSURE * 1.1, [
    { color: '--series-vegam', values: take.motion.map(v => v * EXPOSURE) },
    { color: '--series-toppra', values: new Float64Array(take.t.length).fill(PIXEL_LIMIT * EXPOSURE), dashed: true },
  ], theme);
  chart(time);
  displayed = time;
}
function frame(now) {
  if (take && playing) {
    const rate = Number($('playback').value);
    time = Math.min(take.duration, time + (now - previous) * rate / 1000);
    if (time >= take.duration) setPlaying(false);
  }
  previous = now;
  if (take && displayed !== time) showFrame();
  scene?.render();
  requestAnimationFrame(frame);
}
createScene($('scene'), $('sensor')).then(view => { scene = view; displayed = undefined; }).catch(error => {
  const message = document.createElement('p');
  message.className = 'scene-error';
  message.textContent = '3D view unavailable. ' + error.message;
  $('viewport').append(message);
});
requestTake();
requestAnimationFrame(frame);

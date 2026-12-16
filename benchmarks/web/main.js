import createVegam from '../../wasm/vegam/vegam.js';
import {bookshelf, grids, playbackLoop, replay, sampleIndex, waypointCounts} from './motion.js';
import {comparison, jerkComparison, summary, traces} from './charts.js';

const $ = id => document.getElementById(id);
const time = $('time');
const play = $('play');
const loop = $('loop');
let solver, samples, view, chart, timings;
// Show the transfer on first load, then play the whole move unless scrubbed.
let progress = 0.60, preview = true, playing = false, advance, frame;

function paint() {
  const index = sampleIndex(samples, progress);
  view?.pose(samples.q.subarray(6*index, 6*index+6));
  chart.update(index);
  time.value = progress;
  time.style.setProperty('--progress', progress * 100 + '%');
  const elapsed = samples.t[index].toFixed(3) + ' s';
  $('elapsed').value = elapsed;
  time.setAttribute('aria-valuetext', elapsed);
}

function toggle(on) {
  playing = on;
  cancelAnimationFrame(frame);
  play.setAttribute('aria-label', playing ? 'Pause' : progress === 1 ? 'Replay' : 'Play');
  $('playIcon').setAttribute('d', playing ? 'M5 3h5v18H5ZM14 3h5v18h-5Z' : 'M6 3v18l15-9Z');
  if (playing) {
    if (preview || progress === 1) {
      progress = 0;
      paint();
    }
    preview = false;
    advance = playbackLoop(progress, samples.duration);
    frame = requestAnimationFrame(tick);
  }
}
function tick(now) {
  if (!playing) return;
  progress = advance(now, Number($('rate').value), loop.getAttribute('aria-pressed') === 'true');
  paint();
  if (progress === 1) toggle(false);
  else frame = requestAnimationFrame(tick);
}
function scrub(fraction) {
  preview = false;
  progress = Math.min(1, Math.max(0, fraction));
  toggle(false);
  paint();
}
play.onclick = () => toggle(!playing);
loop.onclick = () => {
  const enabled = loop.getAttribute('aria-pressed') !== 'true';
  loop.setAttribute('aria-pressed', String(enabled));
  loop.title = enabled ? 'Disable looping' : 'Enable looping';
};
time.oninput = () => scrub(Number(time.value));
$('traces').onpointerdown = e => {
  if (!chart || play.disabled) return;
  $('traces').setPointerCapture(e.pointerId);
  scrub(chart.seek(e.clientX));
};
$('traces').onpointermove = e => {
  if ($('traces').hasPointerCapture(e.pointerId)) scrub(chart.seek(e.clientX));
};

function redraw() {
  if (!samples) return;
  chart = traces(samples, $('joint').selectedIndex);
  paint();
}
$('joint').onchange = redraw;
new ResizeObserver(redraw).observe($('traces'));

const waypointMode = () => $('solver').value === 'waypoint';
const waypointSlider = $('waypoints');
let worker;

function showReplay(result) {
  samples = result;
  $('status').textContent = samples.waypointTimes ? 'Live WASM · Experimental' : 'Live WASM';
  $('status').classList.add('live');
  $('solve').textContent = samples.ms.toFixed(2) + ' ms';
  $('duration').textContent = samples.duration.toFixed(3) + ' s';
  view?.path(samples);
  play.disabled = time.disabled = false;
  redraw();
}

function failed(message) {
  $('status').textContent = 'Solve failed';
  $('liveNote').textContent = message;
}

function run() {
  const waypoint = waypointMode();
  $('grid').parentElement.hidden = waypoint;
  waypointSlider.parentElement.hidden = !waypoint;
  const count = waypointCounts[waypointSlider.value];
  waypointSlider.nextElementSibling.value = count;
  waypointSlider.setAttribute('aria-valuetext', count + ' waypoints');
  waypointSlider.style.setProperty('--progress', 100 * waypointSlider.value / waypointSlider.max + '%');
  if (!solver) return;
  // Cancel stale computations before changing the move or solver.
  worker?.terminate();
  worker = null;
  if (progress === 1) progress = 0;
  toggle(false);
  play.disabled = time.disabled = true;
  $('status').classList.remove('live');
  $('status').textContent = 'Solving…';
  $('solve').textContent = $('duration').textContent = '—';
  const move = $('move').value;
  try {
    if (waypoint) {
      $('liveNote').textContent = 'Experimental · Waypoint Solver chooses the path between ' + count +
        ' poses with fixed joint limits of π rad/s, 15 rad/s² and 200 rad/s³. Vertical guides mark arrivals.';
      worker = new Worker(new URL('./waypoint-worker.js', import.meta.url), {type: 'module'});
      worker.onmessage = ({data}) => {
        worker.terminate();
        worker = null;
        if (data.error) failed(data.error);
        else showReplay(data.result);
      };
      worker.onerror = event => failed(event.message || 'Could not load the waypoint solver.');
      worker.postMessage({move, count});
      return;
    }
    const jerk = $('solver').value === 'TOPPRA3';
    $('liveNote').textContent = jerk ?
      'TOPPRA3 limits jerk to ±200 rad/s³. Traces sample the trajectory every 2 ms.' :
      'TOPPRA leaves jerk unconstrained. Jerk is estimated from changes in acceleration at 2 ms intervals.';
    showReplay(replay(solver, move, grids[$('grid').value], jerk));
  } catch (error) {
    failed(error.message);
  }
}
$('move').onchange = $('solver').onchange = waypointSlider.oninput = run;

function recorded() {
  if (timings) comparison(timings, grids[$('grid').value]);
}
$('output').onchange = recorded;
new ResizeObserver(recorded).observe($('scatter'));
const sliders = [$('grid'), $('recordGrid')];
function setGrid(value) {
  for (const slider of sliders) {
    slider.value = value;
    slider.style.setProperty('--progress', 100 * value / slider.max + '%');
    slider.setAttribute('aria-valuetext', grids[value] + ' points');
    slider.nextElementSibling.value = grids[value];
  }
  recorded();
  if (!waypointMode()) run();
}
for (const slider of sliders) slider.oninput = () => setGrid(slider.value);
setGrid($('grid').value);

summary('ur5e/results/m4-max/scaling.csv').then(rows => {
  timings = rows;
  recorded();
}).catch(error => { $('bars').textContent = error.message; });

summary('results/m4-max/scene_retiming/summary.csv').then(rows => {
  const second = rows.filter(r => r.method === 'TOPPRA');
  const medians = second.map(r => r.j_ratio);
  $('sceneSummary').textContent = `At this sampling density, TOPPRA’s median peak jerk ranged from ${Math.min(...medians).toFixed(1)}× to ${Math.max(...medians).toFixed(1)}× the limit across seven UR5 scene families.`;
}).catch(error => { $('sceneSummary').textContent = error.message; });

import('./scene.js').then(module => module.createView($('arm'))).then(scene => {
  view = scene;
  $('reset').hidden = false;
  $('reset').onclick = view.reset;
  $('viewHint').textContent = '·  Drag to orbit';
  if (samples) {
    view.path(samples);
    paint();
  }
}).catch(error => {
  console.warn(error);
  $('viewHint').textContent = '·  3D unavailable';
});

try {
  solver = await createVegam();
  run();
  const points = await fetch('web/bookshelf-small-16.json').then(r => r.json());
  jerkComparison(bookshelf(solver, points, false), bookshelf(solver, points, true));
} catch (error) {
  if (!solver) $('status').textContent = 'WebAssembly unavailable';
  $('jerkPlot').textContent = 'Unable to run the scene comparison. ' + error.message;
}

const viewer = document.getElementById('studyViewer');
const studies = [...document.querySelectorAll('.studies a')];
const frame = viewer.querySelector('.study-image');
const image = frame.querySelector('img');
const zoom = document.getElementById('studyZoom');
let current;

function setZoom(enlarged, x = 0.5, y = 0.5) {
  frame.classList.toggle('zoomed', enlarged);
  zoom.title = enlarged ? 'Zoom out' : 'Zoom in';
  zoom.setAttribute('aria-label', zoom.title);
  if (enlarged) {
    frame.scrollLeft = x * image.clientWidth - frame.clientWidth / 2;
    frame.scrollTop = y * image.clientHeight - frame.clientHeight / 2;
  }
}

function show(index) {
  current = (index + studies.length) % studies.length;
  const study = studies[current];
  document.getElementById('studyTitle').textContent = study.firstChild.textContent.trim();
  document.getElementById('studyCount').textContent = `${current + 1} / ${studies.length}`;
  setZoom(false);
  image.alt = study.querySelector('span').textContent;
  image.src = study.href;
  if (!viewer.open) viewer.showModal();
}

// Keep ordinary image links for modified clicks and browsers without dialog support.
if (viewer.showModal) {
  studies.forEach((study, index) => {
    study.setAttribute('aria-haspopup', 'dialog');
    study.onclick = event => {
      if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      show(index);
    };
  });
}

zoom.onclick = () => setZoom(!frame.classList.contains('zoomed'));
image.onclick = event => {
  // Center the detail the reader clicked, excluding any letterboxing.
  const scale = Math.min(image.clientWidth / image.naturalWidth, image.clientHeight / image.naturalHeight);
  const x = 0.5 + (event.offsetX - image.clientWidth / 2) / (scale * image.naturalWidth);
  const y = 0.5 + (event.offsetY - image.clientHeight / 2) / (scale * image.naturalHeight);
  setZoom(!frame.classList.contains('zoomed'), x, y);
};
document.getElementById('studyClose').onclick = () => viewer.close();
document.getElementById('studyPrev').onclick = () => show(current - 1);
document.getElementById('studyNext').onclick = () => show(current + 1);
viewer.onclick = event => {
  if (event.target === viewer) viewer.close();
};
viewer.onkeydown = event => {
  if (event.key !== 'ArrowLeft' && event.key !== 'ArrowRight') return;
  if (frame.classList.contains('zoomed')) return;
  event.preventDefault();
  show(current + (event.key === 'ArrowLeft' ? -1 : 1));
};

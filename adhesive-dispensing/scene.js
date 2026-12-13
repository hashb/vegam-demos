import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { buildArm, buildFixture } from './cell.js';
import { interpolate } from './planner.js';
import { table, parts, normalAt } from './parts.js';

T.Object3D.DEFAULT_UP.set(0,0,1);

export async function createScene(canvas) {
  const renderer = new T.WebGLRenderer({ canvas, antialias:true });
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFShadowMap;
  renderer.toneMapping = T.ACESFilmicToneMapping;
  const scene = new T.Scene();
  const env = new T.PMREMGenerator(renderer);
  scene.environment = env.fromScene(new RoomEnvironment(), .04).texture;
  scene.environmentIntensity = .75;
  env.dispose();
  const sun = new T.DirectionalLight(0xfff9f0,2.35);
  sun.position.set(3,-4,7);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048,2048);
  Object.assign(sun.shadow.camera,{ near:1,far:13 });
  const rim = new T.DirectionalLight(0xe3ebff,1.55);
  rim.position.set(-1,3,4);
  const fill = new T.HemisphereLight(0xffffff,0xc1cbd7,.9);
  scene.add(sun,sun.target,rim,fill);
  const floor = new T.Mesh(new T.PlaneGeometry(50,50),new T.ShadowMaterial({ opacity:.17 }));
  floor.receiveShadow = true;
  const grid = new T.GridHelper(44,88,0x74869b,0x74869b);
  grid.rotation.x = Math.PI/2;
  grid.position.z = .001;
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  scene.add(floor,grid);
  function render() { renderer.render(scene,camera); }
  function theme() {
    const dark = document.documentElement.dataset.theme === 'dark';
    scene.background = new T.Color(dark ? 0x242930 : 0xe9edf2);
    scene.fog = new T.Fog(scene.background,9,15);
    grid.material.opacity = dark ? .20 : .19;
  }
  window.addEventListener('themechange',theme);
  theme();
  const camera = new T.PerspectiveCamera(21,1,.03,50);
  const controls = new OrbitControls(camera,canvas);
  controls.maxPolarAngle = Math.PI*.49;
  controls.minDistance = .6;
  controls.maxDistance = 16;
  controls.enablePan = false;
  controls.addEventListener('change',render);
  window.addEventListener('themechange',render);
  const arm = new T.Group();
  scene.add(arm);
  const [pose,showPart] = await Promise.all([buildArm(arm),buildFixture(scene)]);
  const marker = new T.Mesh(new T.SphereGeometry(.026), new T.MeshBasicMaterial({ color:0x152639, toneMapped:false }));
  scene.add(marker);
  const guide = new T.Mesh(new T.BufferGeometry(), new T.MeshBasicMaterial({ color:0x485766, toneMapped:false }));
  const bead = new T.Mesh(new T.BufferGeometry(),new T.MeshStandardMaterial({ roughness:.43, metalness:.37, toneMapped:false }));
  scene.add(guide,bead);

  let view = 'cell', count = 0, part = 'glass';
  function lighting() {
    // In close-up, concentrate the shadow map on the gears and the needle.
    const detail = part === 'gearbox' && view !== 'cell';
    scene.environmentIntensity = detail ? .38 : .75;
    fill.intensity = detail ? .45 : .9;
    rim.intensity = detail ? .95 : 1.55;
    if (detail) sun.target.position.set(table.x,table.y,parts.gearbox.height);
    else sun.target.position.set(0,0,0);
    sun.position.set(3,-4,7).add(sun.target.position);
    const bounds = detail ? { left:-.48,right:.48,top:.48,bottom:-.48 } :
      { left:-2,right:3.6,top:3.6,bottom:-2 };
    Object.assign(sun.shadow.camera,bounds);
    sun.shadow.camera.updateProjectionMatrix();
    sun.shadow.normalBias = detail ? .00045 : .003;
    sun.shadow.bias = detail ? -.000025 : -.00024;
    sun.shadow.radius = detail ? 2 : 4;
  }
  function setView(next) {
    view = next;
    lighting();
    const top = view === 'top', close = view === 'detail';
    arm.visible = !top && count > 0;
    marker.visible = top;
    marker.scale.setScalar(part === 'gearbox' ? .32 : 1);
    controls.enableRotate = !top;
    if (top || close) controls.target.set(table.x,table.y,parts[part].height);
    else controls.target.set(1.15,-.04,1.05);
    const dir = top ? [0,-.00001,1] : close ? [.57,-1,1.04] : [.30,-1,.62];
    const zoom = part === 'gearbox' ? .24 : .87;
    if (part === 'gearbox' && close) {
      controls.target.x += .02;
      controls.target.z -= .013;
    }
    const span = top ? zoom*Math.max(1.75,2.42/camera.aspect) :
      close ? zoom*Math.max(1.95,2.67/camera.aspect) : Math.max(3.27,4.46/camera.aspect);
    camera.position.set(...dir).setLength(span/(2*Math.tan(camera.fov*Math.PI/360))).add(controls.target);
    controls.update();
    render();
  }
  new ResizeObserver(() => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    renderer.setSize(w,h,false);
    camera.aspect = w/h;
    camera.updateProjectionMatrix();
    setView(view);
  }).observe(canvas);
  function setTrace(run, mode, nextPart) {
    part = nextPart;
    showPart(part);
    count = run.ratio.length;
    arm.visible = view !== 'top';
    const path = [], normals = [];
    // The FK samples used for the chart also define the deposited geometry.
    for (let i=0; i<=count; i++) {
      const d = (i/count)*run.length;
      const p = new T.Vector3(interpolate(run.s,run.x,d),interpolate(run.s,run.y,d),interpolate(run.s,run.z,d));
      const n = new T.Vector3(...normalAt(part,p.x-table.x,p.y-table.y));
      path.push(p.addScaledVector(n,part === 'gearbox' ? .001 : .003));
      normals.push(n);
    }
    for (const obj of [guide,bead]) obj.geometry.dispose();
    guide.material.color.setHex(part === 'glass' ? 0xd9eafa : 0x485766);
    const gear = part === 'gearbox';
    guide.geometry = tube(path, normals, () => gear ? .0018 : .005, gear ? 2 : 6);
    bead.geometry = tube(path, normals, i => (part === 'gearbox' ? .0023 : .012) * Math.min(2.25,Math.sqrt(run.ratio[Math.min(i,count-1)])));
    bead.material.color.setHex(mode === 'tool' ? (gear ? 0x072554 : 0x003dbb) : 0xc44301);
    bead.material.emissive.copy(bead.material.color).multiplyScalar(.22);
  }
  function draw(q, fraction) {
    marker.position.copy(pose(q,parts[part].gap));
    bead.geometry.setDrawRange(0,Math.ceil(fraction*count)*sides*6);
    const dash = part === 'gearbox' ? 2 : 6;
    const start = Math.ceil(fraction*count/(2*dash))*dash;
    guide.geometry.setDrawRange(start*sides*6,Infinity);
    render();
  }
  return { setView, setTrace, draw };
}

const sides = 10;
function tube(path, normals, radius, dash = 0) {
  const positions = [], indices = [];
  path.forEach((p,i) => {
    const delta = path[Math.min(i+1,path.length-1)].clone().sub(path[Math.max(i-1,0)]).normalize();
    const r = radius(i), n = normals[i], side = n.clone().cross(delta).normalize();
    for (let j=0; j<sides; j++) {
      const a = j*2*Math.PI/sides, w = r*Math.cos(a);
      const h = r*Math.sin(a);
      positions.push(p.x+w*side.x+h*n.x, p.y+w*side.y+h*n.y, p.z+w*side.z+h*n.z);
      if (i === path.length-1 || (dash && i%(2*dash) >= dash)) continue;
      const u = i*sides+j, v = i*sides+(j+1)%sides;
      indices.push(u,v,u+sides,v,v+sides,u+sides);
    }
  });
  const geo = new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(positions,3));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

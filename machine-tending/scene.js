import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { UR5_CHAIN, TCP_OFFSET, linkPoses } from '../bin-picking/kinematics.js';
import { BLANK, CELL_BOXES, DOOR, DOOR_TRAVEL, MACHINE } from './cell.js';

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.2, 7);
  const room = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  scene.environmentIntensity = 0.9;
  room.dispose();
  pmrem.dispose();

  const camera = new THREE.PerspectiveCamera(34, 1, 0.04, 20);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minDistance = 1.0;
  controls.maxDistance = 5;
  controls.maxPolarAngle = Math.PI / 2.01;
  controls.enableDamping = true;
  function resetView() {
    camera.position.set(-1.92, -1.72, 1.85);
    controls.target.set(0.40, 0.01, 0.79);
    controls.update();
  }
  resetView();

  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6a6a66, 1.0));
  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(-0.8, -0.6, 3.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.6, right: 1.6, bottom: -1.6, top: 1.6, near: 0.5, far: 6 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, 0.85);
  fill.position.set(2, -2, 1.5);
  scene.add(fill);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshStandardMaterial({ roughness: 0.94 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(12, 48, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.33;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const cabinet = material(0xc1ccd0, 0.24), dark = material(0x263442, 0.35);
  const steel = material(0x838f97, 0.75), enamel = material(0x497083, 0.38);
  const safety = material(0xcf7938, 0.24);
  const machining = new THREE.MeshStandardMaterial({ color: 0x537264, emissive: 0x050d09 });
  for (const { id, c, h } of CELL_BOXES) {
    if (id === 'pedestal') continue;
    const mat = id === 'fixture' ? steel : id.endsWith('nest') ? dark : id === 'machine base' ? enamel : cabinet;
    scene.add(mesh(new RoundedBoxGeometry(...h.map(x => x * 2), 2, 0.006), c, mat));
    if (id.endsWith('nest')) {
      const top = c[2] + h[2];
      scene.add(cuboid([h[0] * 2 + 0.018, h[1] * 2 + 0.018, 0.018], [c[0], c[1], top - 0.009], steel));
      scene.add(cuboid([0.01, 0.10, 0.028], [c[0] - h[0] - 0.006, c[1], top - 0.045], id === 'pick nest' ? safety : enamel));
    }
  }

  const { front, y, width, sill, header } = MACHINE;
  scene.add(cylinder(0.096, 0.9144, [0, 0, 0.4572], dark));
  scene.add(cylinder(0.16, 0.024, [0, 0, 0.012], steel));
  const surround = [y - width / 2 - 0.017, y + width / 2 + 0.017];
  for (const side of surround) scene.add(cuboid([0.035, 0.026, header - sill], [front - 0.015, side, (sill + header) / 2], safety));
  scene.add(cuboid([0.048, width + 0.044, 0.033], [front - 0.01, y, sill - 0.014], dark));
  scene.add(cylinder(0.056, 0.10, [0.73, y, 1.35], dark));
  scene.add(cylinder(0.024, 0.076, [0.73, y, 1.28], steel));
  scene.add(cuboid([0.02, 0.12, 0.055], [front - 0.012, y - width * 0.34, 1.477], dark));
  scene.add(cuboid([0.013, 0.024, 0.009], [front - 0.025, y - width * 0.40, 1.477], machining));
  for (let i = 1; i <= 4; ++i) {
    scene.add(cuboid([0.012, 0.21, 0.009], [front - 0.006, y, 0.29 + i * 0.023], dark));
  }

  const door = new THREE.Group();
  const [x, dy, dz] = DOOR.c;
  const [, hy, hz] = DOOR.h;
  const glass = new THREE.MeshPhysicalMaterial({ color: 0x476370, transparent: true, opacity: 0.44, roughness: 0.17, depthWrite: false });
  door.add(cuboid([0.017, 2 * hy, 0.15], [x, dy, dz + hz - 0.075], enamel));
  door.add(cuboid([0.017, 2 * hy, 0.19], [x, dy, dz - hz + 0.095], enamel));
  const windowHeight = 2 * hz - 0.34;
  for (const side of [-1, 1]) door.add(cuboid([0.017, 0.060, windowHeight], [x, dy + side * (hy - 0.03), dz + 0.02], enamel));
  const window = cuboid([0.014, 2 * hy - 0.12, windowHeight], [x, dy, dz + 0.02], glass);
  window.castShadow = false;
  door.add(window, cuboid([0.044, 0.19, 0.023], [x - 0.025, dy, dz - hz + 0.13], dark));
  for (const panel of door.children) panel.position.z -= sill;
  scene.add(door);

  const loader = new GLTFLoader();
  const assets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));
  const robot = assets.map(({ scene: mesh }) => {
    mesh.traverse(o => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    mesh.matrixAutoUpdate = false;
    scene.add(mesh);
    return mesh;
  });
  const gripper = new THREE.Group();
  gripper.matrixAutoUpdate = false;
  gripper.add(cylinder(0.031, 0.035, [0, 0, 0.0175], dark));
  gripper.add(cylinder(0.023, TCP_OFFSET - 0.055, [0, 0, 0.035 + (TCP_OFFSET - 0.055) / 2], steel));
  gripper.add(cylinder(0.043, 0.02, [0, 0, TCP_OFFSET - 0.01], dark));
  scene.add(gripper);

  const raw = material(0xb88b53, 0.62);
  const finished = material(0xb5c7ce, 0.83);
  const blank = cylinder(BLANK.radius, BLANK.height, [0, 0, 0], raw);
  const shoulder = cylinder(BLANK.radius * 0.67, 0.006, [0, BLANK.height / 2, 0], steel);
  blank.add(shoulder);
  scene.add(blank);

  const pathMaterials = ['--series-vegam', '--series-toppra'].map(() => new LineMaterial({ linewidth: 2.4, toneMapped: false }));
  const paths = pathMaterials.map(mat => {
    const line = new LineSegments2(new LineSegmentsGeometry(), mat);
    line.visible = false;
    scene.add(line);
    return line;
  });
  function applyTheme() {
    const style = getComputedStyle(document.documentElement);
    const color = (name) => style.getPropertyValue(name).trim();
    scene.background.set(color('--scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('--floor'));
    grid.material.color.set(color('--floor-grid'));
    pathMaterials[0].color.set(color('--series-vegam'));
    pathMaterials[1].color.set(color('--series-toppra'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();

  function setPaths(moves) {
    const positions = [[], []];
    for (const { tcp, t, slow } of moves) {
      const step = Math.max(1, Math.floor(t.length / 220));
      for (let i = 0; i < t.length - 1; i += step) {
        const j = Math.min(i + step, t.length - 1);
        positions[Number(!!(slow[i] || slow[j]))].push(...tcp.subarray(i * 3, i * 3 + 3), ...tcp.subarray(j * 3, j * 3 + 3));
      }
    }
    paths.forEach((line, i) => {
      line.geometry.dispose();
      line.geometry = new LineSegmentsGeometry();
      line.visible = positions[i].length > 0;
      if (line.visible) line.geometry.setPositions(positions[i]);
    });
  }

  function setFrame(q, part, isFinished, openness, cutting) {
    const { links, flange, tcp } = linkPoses(q);
    robot.forEach((mesh, i) => { mesh.matrix.set(...links[i]); mesh.matrixWorldNeedsUpdate = true; });
    gripper.matrix.set(...flange);
    gripper.matrixWorldNeedsUpdate = true;
    door.position.z = sill + DOOR_TRAVEL * openness;
    door.scale.z = Math.max(0.002, 1 - openness);
    machining.emissive.setHex(cutting ? 0x5ad996 : 0x050d09);
    const [px, py, pz] = part ?? [tcp[3], tcp[7], tcp[11]];
    blank.position.set(px, py, pz - BLANK.height / 2);
    blank.material = isFinished ? finished : raw;
    shoulder.visible = isFinished;
  }

  function resize() {
    const { width: w, height: h } = canvas.getBoundingClientRect();
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.fov = THREE.MathUtils.clamp(40 / camera.aspect, 34, 54);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas);
  resize();
  return { resetView, setPaths, setFrame, render() { controls.update(); renderer.render(scene, camera); } };
}

function material(color, metalness = 0) {
  return new THREE.MeshStandardMaterial({ color, metalness, roughness: 0.47 });
}

function cuboid(size, position, mat) {
  return mesh(new THREE.BoxGeometry(...size), position, mat);
}

function cylinder(radius, depth, position, mat) {
  const object = mesh(new THREE.CylinderGeometry(radius, radius, depth, 48), position, mat);
  object.rotation.x = Math.PI / 2;
  return object;
}

function mesh(geometry, position, mat) {
  const object = new THREE.Mesh(geometry, mat);
  object.position.set(...position);
  object.castShadow = object.receiveShadow = true;
  return object;
}

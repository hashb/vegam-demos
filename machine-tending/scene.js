import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { UR5_CHAIN, TCP_OFFSET, linkPoses } from '../bin-picking/kinematics.js';
import { BLANK, CELL_BOXES, DOOR, DOOR_TRAVEL, MACHINE, POSES } from './cell.js';

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.6, 8.2);
  const room = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  scene.environmentIntensity = 0.9;
  room.dispose();
  pmrem.dispose();

  const camera = new THREE.PerspectiveCamera(34, 1, 0.04, 20);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minDistance = 0.65;
  controls.maxDistance = 5.5;
  controls.maxPolarAngle = Math.PI / 2.01;
  controls.enableDamping = true;

  function setView(view = 'orbit') {
    if (view === 'closeup') {
      camera.position.set(-0.35, -1.25, 1.42);
      controls.target.set(0.62, MACHINE.y, 0.96);
    } else {
      camera.position.set(-1.52, -2.02, 1.98);
      controls.target.set(0.45, 0.06, 0.80);
    }
    controls.update();
  }
  setView('orbit');

  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6a6a66, 1.05));
  const sun = new THREE.DirectionalLight(0xffffff, 2.05);
  sun.position.set(-0.9, -0.8, 3.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.8, right: 1.8, bottom: -1.8, top: 1.8, near: 0.5, far: 6.5 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, 0.85);
  fill.position.set(2, -2, 1.5);
  scene.add(fill);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.MeshStandardMaterial({ roughness: 0.94 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(14, 56, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.32;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const cabinet = material(0xc4cfd4, 0.22, 0.44);
  const dark = material(0x25323f, 0.34, 0.48);
  const steel = material(0x88949d, 0.72, 0.34);
  const chrome = material(0xcad2d8, 0.86, 0.22);
  const enamel = material(0x3f6578, 0.34, 0.42);
  const safety = material(0xd97828, 0.22, 0.42);
  const machining = new THREE.MeshStandardMaterial({ color: 0x3b6052, emissive: 0x050d09 });

  for (const { id, c, h } of CELL_BOXES) {
    if (id === 'pedestal') continue;
    const mat = id === 'fixture' ? steel : id.endsWith('nest') ? dark : id === 'machine base' ? enamel : cabinet;
    scene.add(mesh(new RoundedBoxGeometry(...h.map(x => x * 2), 2, 0.006), c, mat));
    if (id.endsWith('nest')) {
      const top = c[2] + h[2];
      scene.add(cuboid([h[0] * 2 + 0.02, h[1] * 2 + 0.02, 0.018], [c[0], c[1], top - 0.009], steel));
      // Nest locating ring
      const ring = new THREE.Mesh(new THREE.TorusGeometry(BLANK.radius + 0.006, 0.004, 10, 40), id === 'pick nest' ? safety : enamel);
      ring.position.set(c[0], c[1], top + 0.002);
      ring.castShadow = ring.receiveShadow = true;
      scene.add(ring);
      scene.add(cuboid([0.01, 0.11, 0.028], [c[0] - h[0] - 0.006, c[1], top - 0.045], id === 'pick nest' ? safety : enamel));
    }
  }

  // Interior vise jaws and T-slot table inside CNC cabinet
  const { front, back, y, width, sill, header } = MACHINE;
  const fixtureTop = POSES.seat[2] - BLANK.height - 0.004;
  for (const dy of [-0.088, 0.088]) {
    scene.add(cuboid([0.13, 0.018, 0.022], [POSES.seat[0], y + dy, fixtureTop + 0.011], dark));
  }
  for (let i = -2; i <= 2; ++i) {
    scene.add(cuboid([back - front - 0.08, 0.01, 0.004], [(front + back) / 2, y + i * 0.09, sill + 0.002], dark));
  }

  // Robot pedestal + mounting flange
  scene.add(cylinder(0.096, 0.9144, [0, 0, 0.4572], dark));
  scene.add(cylinder(0.16, 0.024, [0, 0, 0.012], steel));
  scene.add(cylinder(0.11, 0.018, [0, 0, 0.91], steel));

  // Safety orange doorway trim (marks slow zone threshold)
  const surround = [y - width / 2 - 0.017, y + width / 2 + 0.017];
  for (const side of surround) scene.add(cuboid([0.036, 0.028, header - sill], [front - 0.015, side, (sill + header) / 2], safety));
  scene.add(cuboid([0.048, width + 0.044, 0.033], [front - 0.01, y, sill - 0.014], dark));

  // CNC Spindle + animated cutting tool + interior work light
  scene.add(cylinder(0.062, 0.12, [POSES.seat[0], y, 1.35], dark));
  const spindleTool = new THREE.Group();
  spindleTool.position.set(POSES.seat[0], y, 1.24);
  spindleTool.add(cylinder(0.028, 0.06, [0, 0, 0.03], steel));
  spindleTool.add(cylinder(0.011, 0.09, [0, 0, -0.04], chrome));
  scene.add(spindleTool);
  const workLight = new THREE.PointLight(0x88e8c8, 0, 1.4, 2);
  workLight.position.set(POSES.seat[0], y, 1.15);
  scene.add(workLight);

  // Control bezel + ventilation louvers on CNC front
  scene.add(cuboid([0.02, 0.12, 0.055], [front - 0.012, y - width * 0.34, 1.477], dark));
  scene.add(cuboid([0.013, 0.024, 0.009], [front - 0.025, y - width * 0.40, 1.477], machining));
  for (let i = 1; i <= 4; ++i) {
    scene.add(cuboid([0.012, 0.21, 0.009], [front - 0.006, y, 0.29 + i * 0.023], dark));
  }

  // Stack light tower on roof of CNC
  const towerX = front + 0.08, towerY = y - width / 2 + 0.05;
  scene.add(cylinder(0.014, 0.09, [towerX, towerY, 1.57], dark));
  const lampCut = new THREE.MeshStandardMaterial({ color: 0x358c6c, emissive: 0x061510, roughness: 0.3 });
  const lampDoor = new THREE.MeshStandardMaterial({ color: 0xc97b2b, emissive: 0x180e04, roughness: 0.3 });
  const lampTend = new THREE.MeshStandardMaterial({ color: 0x2f6ec4, emissive: 0x051020, roughness: 0.3 });
  scene.add(cylinder(0.022, 0.032, [towerX, towerY, 1.625], lampTend));
  scene.add(cylinder(0.022, 0.032, [towerX, towerY, 1.660], lampDoor));
  scene.add(cylinder(0.022, 0.032, [towerX, towerY, 1.695], lampCut));
  scene.add(cylinder(0.023, 0.01, [towerX, towerY, 1.716], dark));

  // Sliding safety shutter
  const door = new THREE.Group();
  const [x, dy, dz] = DOOR.c;
  const [, hy, hz] = DOOR.h;
  const glass = new THREE.MeshPhysicalMaterial({ color: 0x476370, transparent: true, opacity: 0.44, roughness: 0.16, depthWrite: false });
  door.add(cuboid([0.017, 2 * hy, 0.15], [x, dy, dz + hz - 0.075], enamel));
  door.add(cuboid([0.017, 2 * hy, 0.19], [x, dy, dz - hz + 0.095], enamel));
  const windowHeight = 2 * hz - 0.34;
  for (const side of [-1, 1]) door.add(cuboid([0.017, 0.060, windowHeight], [x, dy + side * (hy - 0.03), dz + 0.02], enamel));
  const windowPane = cuboid([0.014, 2 * hy - 0.12, windowHeight], [x, dy, dz + 0.02], glass);
  windowPane.castShadow = false;
  door.add(windowPane, cuboid([0.044, 0.19, 0.023], [x - 0.025, dy, dz - hz + 0.13], dark));
  for (const panel of door.children) panel.position.z -= sill;
  scene.add(door);

  // UR5 robot + pneumatic parallel gripper
  const loader = new GLTFLoader();
  const assets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));
  const robot = assets.map(({ scene: meshObj }) => {
    meshObj.traverse(o => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    meshObj.matrixAutoUpdate = false;
    scene.add(meshObj);
    return meshObj;
  });
  const gripper = new THREE.Group();
  gripper.matrixAutoUpdate = false;
  gripper.add(cylinder(0.032, 0.035, [0, 0, 0.0175], dark));
  gripper.add(cylinder(0.024, TCP_OFFSET - 0.055, [0, 0, 0.035 + (TCP_OFFSET - 0.055) / 2], steel));
  gripper.add(cylinder(0.044, 0.02, [0, 0, TCP_OFFSET - 0.01], dark));
  // 3 compact chuck fingers
  for (let i = 0; i < 3; ++i) {
    const a = (i * 2 * Math.PI) / 3;
    gripper.add(cuboid([0.014, 0.014, 0.026], [0.046 * Math.cos(a), 0.046 * Math.sin(a), TCP_OFFSET - 0.002], chrome));
  }
  scene.add(gripper);

  // Workpiece: raw bronze blank vs machined bright aluminum finished part
  const raw = material(0xb98548, 0.58, 0.42);
  const finished = material(0xcbd6dc, 0.86, 0.24);
  const bore = material(0x28323c, 0.4, 0.6);
  const blank = cylinder(BLANK.radius, BLANK.height, [0, 0, 0], raw);
  const shoulder = cylinder(BLANK.radius * 0.72, 0.008, [0, BLANK.height / 2 + 0.003, 0], chrome);
  const centerBore = cylinder(BLANK.radius * 0.34, 0.009, [0, BLANK.height / 2 + 0.0035, 0], bore);
  blank.add(shoulder, centerBore);
  scene.add(blank);

  // Planned paths: blue in open air, orange in doorway / interior slow zone
  let pathVisible = true;
  const pathMaterials = ['--series-vegam', '--series-toppra'].map(() => new LineMaterial({ linewidth: 2.5, toneMapped: false }));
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
      line.userData.hasData = positions[i].length > 0;
      line.visible = pathVisible && line.userData.hasData;
      if (line.userData.hasData) line.geometry.setPositions(positions[i]);
    });
  }

  function showPath(v) {
    pathVisible = v;
    for (const line of paths) line.visible = v && !!line.userData.hasData;
  }

  let spindlePhase = 0;
  function setFrame(q, part, isFinished, openness, cutting, doorMoving = false) {
    const { links, flange, tcp } = linkPoses(q);
    robot.forEach((meshObj, i) => { meshObj.matrix.set(...links[i]); meshObj.matrixWorldNeedsUpdate = true; });
    gripper.matrix.set(...flange);
    gripper.matrixWorldNeedsUpdate = true;
    door.position.z = sill + DOOR_TRAVEL * openness;
    door.scale.z = Math.max(0.002, 1 - openness);
    machining.emissive.setHex(cutting ? 0x5ad996 : 0x050d09);
    lampCut.emissive.setHex(cutting ? 0x45e89e : 0x061510);
    lampDoor.emissive.setHex(doorMoving ? 0xff9b38 : 0x180e04);
    lampTend.emissive.setHex(!cutting && !doorMoving ? 0x4298ff : 0x051020);
    workLight.intensity = cutting ? 1.8 : 0.25;
    if (cutting) {
      spindlePhase += 0.45;
      spindleTool.position.z = 1.06 + 0.02 * Math.sin(spindlePhase * 0.2);
      spindleTool.rotation.z = spindlePhase;
    } else {
      spindleTool.position.z = 1.24;
    }
    const [px, py, pz] = part ?? [tcp[3], tcp[7], tcp[11]];
    blank.position.set(px, py, pz - BLANK.height / 2);
    blank.material = isFinished ? finished : raw;
    shoulder.visible = centerBore.visible = isFinished;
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
  return {
    resetView: () => setView('orbit'),
    setView,
    showPath,
    setPaths,
    setFrame,
    render() { controls.update(); renderer.render(scene, camera); },
  };
}

function material(color, metalness = 0, roughness = 0.46) {
  return new THREE.MeshStandardMaterial({ color, metalness, roughness });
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

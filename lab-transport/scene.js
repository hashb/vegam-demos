import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { TCP_OFFSET, UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { BENCH, DOCK_HEIGHT, INSTRUMENTS, RACK, STATIONS } from './cell.js';
import { CUP } from './liquid.js';
import { createPipetteTools } from './pipette-scene.js';

const LAB_PATH = new URL('../assets/labware/', import.meta.url);

export async function createScene(canvas, { pipette = false } = {}) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.7, 8);
  const pmrem = new THREE.PMREMGenerator(renderer);
  const room = new RoomEnvironment();
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  scene.environmentIntensity = 0.87;
  room.dispose();
  pmrem.dispose();

  const camera = new THREE.PerspectiveCamera(36, 1, 0.022, 30);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.maxDistance = 5;
  orbit.maxPolarAngle = Math.PI / 2;
  let inspecting = false;
  const cameraShift = new THREE.Vector3();
  function resetView() {
    inspecting = false;
    orbit.minDistance = 0.65;
    orbit.target.set(0.49, 0.02, pipette ? 1.04 : 0.92);
    camera.position.set(-0.88, -1.96, pipette ? 1.76 : 1.56);
    orbit.update();
  }
  resetView();

  const tracking = {
    update(point) {
      if (!inspecting) return;
      cameraShift.copy(point).sub(orbit.target);
      camera.position.add(cameraShift);
      orbit.target.copy(point);
    },
    start(point, offset) {
      inspecting = true;
      orbit.minDistance = 0.22;
      orbit.target.copy(point);
      camera.position.copy(point).add(offset);
      orbit.update();
    },
  };

  const hemi = new THREE.HemisphereLight(0xf0f6ff, 0x7d807c, 1.25);
  scene.add(hemi);
  const sun = new THREE.DirectionalLight(0xfff8ef, 2.2);
  sun.position.set(-0.6, -0.65, 3.35);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.45, right: 1.45, top: 1.45, bottom: -1.45, near: 0.5, far: 6 });
  sun.shadow.normalBias = 0.007;
  sun.shadow.bias = -0.0003;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.9);
  fill.position.set(2, 0.9, 2.1);
  scene.add(fill);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshStandardMaterial({ roughness: 0.9 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(12, 48, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.23;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const mat = (color, metalness = 0.16) => new THREE.MeshStandardMaterial({ color, metalness, roughness: 0.48 });
  const graphite = mat(0x283440), jawMetal = mat(0x8999a4, 0.66), rubber = mat(0x233236, 0.03);
  const mesh = (parent, geometry, material, position) => {
    const m = new THREE.Mesh(geometry, material);
    m.position.set(...position);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  };
  const box = (parent, size, material, position, radius = 0.004) =>
    mesh(parent, new RoundedBoxGeometry(...size, 2, radius), material, position);
  const cylinder = (parent, radius, height, material, position) => {
    const g = new THREE.CylinderGeometry(radius, radius, height, 40);
    g.rotateX(Math.PI / 2);
    return mesh(parent, g, material, position);
  };

  const loader = new GLTFLoader();
  const load = name => loader.loadAsync(new URL(`${name}.glb`, LAB_PATH).href).then(gltf => gltf.scene);
  const [[bench, centrifuge, spectrophotometer, labware, washBottle], assets] = await Promise.all([
    Promise.all(['bench', 'centrifuge', 'spectrophotometer', pipette ? 'beaker-100ml' : 'rack', 'wash-bottle'].map(load)),
    Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(new URL(`../assets/ur5/${link}.glb`, import.meta.url).href))),
  ]);
  function enableShadows(model) {
    model.traverse(o => {
      if (o.isMesh) {
        o.castShadow = !o.material.transparent && !o.material.transmission;
        o.receiveShadow = true;
      }
    });
  }
  function placeModel(model, position, yaw, scale) {
    // The GLBs use Y up, with the equipment front facing local +Z.
    const base = new THREE.Group();
    model.rotation.x = Math.PI / 2;
    model.scale.set(...scale);
    base.add(model);
    base.position.set(...position);
    base.rotation.z = yaw;
    enableShadows(model);
    scene.add(base);
    return base;
  }
  bench.traverse(o => {
    if (!o.isMesh) return;
    o.material.roughness = Math.max(o.material.roughness, 0.43);
    o.material.metalness = Math.min(o.material.metalness, 0.58);
    o.material.color.multiplyScalar(0.74);
  });
  placeModel(bench, [BENCH.x, 0, 0], -Math.PI / 2, [BENCH.width / 1.8, BENCH.top / 0.9, BENCH.depth / 0.7]);
  placeModel(centrifuge, INSTRUMENTS.centrifuge, -Math.PI / 2, [1, 1, 1]);
  placeModel(spectrophotometer, INSTRUMENTS.analyzer, -Math.PI / 2, [0.176, 0.176, 0.176]);
  // The spectrophotometer's source origin is at its centre instead of its feet.
  spectrophotometer.position.z = 0.578 * 0.176;
  placeModel(washBottle, INSTRUMENTS.washBottle, -Math.PI / 2, [1, 1, 1]);

  const links = assets.map(({ scene: link }) => {
    enableShadows(link);
    link.matrixAutoUpdate = false;
    scene.add(link);
    return link;
  });
  cylinder(scene, 0.100, 0.902, graphite, [0, 0, 0.456]);
  cylinder(scene, 0.132, 0.020, jawMetal, [0, 0, 0.010]);
  cylinder(scene, 0.112, 0.014, jawMetal, [0, 0, 0.9074]);
  for (const x of [-0.077, 0.077]) {
    for (const y of [-0.077, 0.077]) cylinder(scene, 0.008, 0.006, graphite, [x, y, 0.023]);
  }

  let pathVisible = true;
  const carryMat = new LineMaterial({ linewidth: 2.4, toneMapped: false });
  const emptyMat = new LineMaterial({ linewidth: 1.4, transparent: true, opacity: 0.45, toneMapped: false });
  const carryPath = new LineSegments2(new LineSegmentsGeometry(), carryMat);
  const emptyPath = new LineSegments2(new LineSegmentsGeometry(), emptyMat);
  carryPath.visible = emptyPath.visible = false;
  scene.add(carryPath, emptyPath);

  function toSegments(pts, stride = 3) {
    const out = [];
    const n = Math.floor(pts.length / stride);
    const step = Math.max(1, Math.floor(n / 180));
    for (let i = 0; i < n - 1; i += step) {
      const j = Math.min(i + step, n - 1);
      out.push(pts[i * stride], pts[i * stride + 1], pts[i * stride + 2],
        pts[j * stride], pts[j * stride + 1], pts[j * stride + 2]);
    }
    return out;
  }

  function setPath(carryPts, returnPts, stride = 3) {
    for (const [line, pts] of [[carryPath, carryPts], [emptyPath, returnPts]]) {
      line.geometry.dispose();
      line.geometry = new LineSegmentsGeometry();
      const segs = pts ? toSegments(pts, stride) : [];
      line.userData.hasData = segs.length > 0;
      line.visible = pathVisible && line.userData.hasData;
      if (line.userData.hasData) line.geometry.setPositions(segs);
    }
  }
  function showPath(v) {
    pathVisible = v;
    for (const line of [carryPath, emptyPath]) line.visible = v && !!line.userData.hasData;
  }

  function applyTheme() {
    const css = getComputedStyle(document.body);
    const color = name => css.getPropertyValue(name).trim();
    scene.background.set(color('--scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('--floor'));
    grid.material.color.set(color('--floor-grid'));
    carryMat.color.set(color('--series') || color('--series-vegam'));
    emptyMat.color.set(color('--muted'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();
  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.fov = THREE.MathUtils.clamp(43 / camera.aspect, 35, 59);
    camera.updateProjectionMatrix();
  }).observe(canvas);
  function setRobot(q) {
    const { links: poses, flange, tcp } = linkPoses(q);
    links.forEach((link, i) => { link.matrix.set(...poses[i]); link.matrixWorldNeedsUpdate = true; });
    return { flange, tcp };
  }
  const common = { resetView, setPath, showPath, applyTheme, render() { orbit.update(); renderer.render(scene, camera); } };
  if (pipette) return { ...common, ...createPipetteTools({ scene, beaker: labware, mesh, box, cylinder, mat, setRobot, tracking }) };

  const dockTop = mat(0x60797c, 0.05);
  const docks = [STATIONS.rack, STATIONS.analyzer].map(([x, y]) => {
    const dock = new THREE.Group();
    dock.position.set(x, y, BENCH.top);
    box(dock, [0.178, 0.090, 0.006], jawMetal, [0, 0, 0.003], 0.002);
    box(dock, [0.144, 0.055, DOCK_HEIGHT - 0.006], dockTop, [0, 0, 0.008], 0.001);
    for (const xPad of [-0.079, 0.079]) {
      for (const yPad of [-0.032, 0.032]) cylinder(dock, 0.003, 0.001, graphite, [xPad, yPad, 0.0065]);
    }
    scene.add(dock);
    return dock;
  });
  function setDockPoses(start, end) {
    [start, end].forEach((q, i) => {
      const { tcp } = linkPoses(q);
      docks[i].rotation.z = Math.atan2(tcp[4], tcp[0]);
    });
  }

  const gripper = new THREE.Group();
  gripper.matrixAutoUpdate = false;
  cylinder(gripper, 0.036, 0.015, jawMetal, [0, 0, 0.0075]);
  box(gripper, [0.088, 0.065, 0.033], graphite, [0, 0, 0.030]);
  box(gripper, [0.193, 0.050, 0.014], jawMetal, [0, 0, 0.043]);
  cylinder(gripper, 0.003, 0.001, mat(0x76cba7), [0.027, -0.033, 0.030]).rotation.x = Math.PI / 2;
  const fingers = [-1, 1].map(side => {
    const jaw = new THREE.Group();
    box(jaw, [0.019, 0.036, 0.029], graphite, [0, 0, 0.056]);
    box(jaw, [0.011, 0.023, 0.110], jawMetal, [0, 0, 0.122]);
    box(jaw, [0.012, 0.024, 0.024], rubber, [-0.007 * side, 0, TCP_OFFSET - 0.047], 0.003);
    gripper.add(jaw);
    return { jaw, side };
  });
  scene.add(gripper);

  const rack = new THREE.Group();
  rack.matrixAutoUpdate = false;
  labware.rotation.x = Math.PI / 2;
  enableShadows(labware);
  labware.traverse(o => { if (o.isMesh && o.material.transparent) o.renderOrder = 3; });
  rack.add(labware);
  rack.matrix.makeTranslation(...STATIONS.rack);
  scene.add(rack);

  // All six open tubes use the same calculated free surface at the rack's
  // origin. The glass and polypropylene rack stay in the original GLB meshes.
  const water = new THREE.MeshPhysicalMaterial({ color: 0x1e84ba, roughness: 0.14, metalness: 0, clearcoat: 0.65 });
  const r = CUP.radius * 0.98;
  const waterGeo = new THREE.LatheGeometry([
    new THREE.Vector2(0, 0), new THREE.Vector2(r * 0.60, 0.0015), new THREE.Vector2(r, 0.007),
    new THREE.Vector2(r, 1), new THREE.Vector2(0, 1),
  ], 48);
  waterGeo.rotateX(Math.PI / 2);
  const waterPositions = waterGeo.getAttribute('position');
  const waterTop = [];
  for (let i = 0; i < waterPositions.count; ++i) {
    if (waterPositions.getZ(i) <= 0.5) continue;
    waterTop.push(i);
    waterPositions.setZ(i, CUP.fillDepth);
  }
  waterGeo.computeVertexNormals();
  waterGeo.boundingSphere = new THREE.Sphere(new THREE.Vector3(0, 0, CUP.height / 2), CUP.height * 0.55);
  const waterBottom = RACK.rimHeight - CUP.height;
  for (let i = 0; i < RACK.tubes; ++i) {
    const x = (i - (RACK.tubes - 1) / 2) * RACK.tubePitch;
    const sample = mesh(rack, waterGeo, water, [x, 0, waterBottom]);
    sample.castShadow = false;
  }

  const trayRotation = new THREE.Matrix4().makeRotationX(Math.PI);
  const tcpMatrix = new THREE.Matrix4();
  const rackTarget = new THREE.Vector3();
  const rackCameraOffset = new THREE.Vector3(-0.32, -0.26, 0.19);
  function rackPoint() {
    rackTarget.setFromMatrixPosition(rack.matrix);
    rackTarget.z += 0.103;
    return rackTarget;
  }
  function inspectRack() { tracking.start(rackPoint(), rackCameraOffset); }

  // Visual spill puddle on the bench below the rack when water overflows in Joint limits mode.
  const puddleMat = new THREE.MeshPhysicalMaterial({ color: 0x1e84ba, roughness: 0.12, transparent: true, opacity: 0.65, depthWrite: false });
  const puddles = Array.from({ length: 6 }, () => {
    const p = mesh(scene, new THREE.CircleGeometry(0.018, 24), puddleMat, [0, 0, BENCH.top + 0.0007]);
    p.castShadow = false;
    p.visible = false;
    return p;
  });

  function setFrame(q, parkedAt, depth, sx, sy, opening, spillSpots = []) {
    const { flange, tcp } = setRobot(q);
    gripper.matrix.set(...flange);
    gripper.matrixWorldNeedsUpdate = true;
    for (const { jaw, side } of fingers) jaw.position.x = side * (0.083 + 0.017 * opening);
    const trayTcp = parkedAt ? linkPoses(parkedAt).tcp : tcp;
    rack.matrix.copy(tcpMatrix.set(...trayTcp).multiply(trayRotation));
    rack.matrixWorldNeedsUpdate = true;
    for (const i of waterTop) {
      const z = depth + sx * waterPositions.getX(i) + sy * waterPositions.getY(i);
      waterPositions.setZ(i, THREE.MathUtils.clamp(z, 0.007, CUP.height));
    }
    waterPositions.needsUpdate = true;
    waterGeo.computeVertexNormals();
    puddles.forEach((p, idx) => {
      const s = spillSpots[idx];
      p.visible = !!s;
      if (s) {
        p.position.set(s.x, s.y, BENCH.top + 0.0007);
        p.scale.setScalar(s.scale);
      }
    });
    tracking.update(rackPoint());
  }

  return { ...common, inspectRack, setDockPoses, setFrame };
}

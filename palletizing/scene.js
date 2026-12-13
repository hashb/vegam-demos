// three.js scene of the palletizing cell: UR5 with a vacuum gripper, a belt
// conveyor, a pallet and the cases.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { linkPoses, TCP_OFFSET } from '../bin-picking/kinematics.js';
import { CASE, CONVEYOR, PICK, PALLET, GRIPPER, RATED_PAYLOAD } from './cell.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.2, 7);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.9;

  const camera = new THREE.PerspectiveCamera(35, 1, 0.05, 50);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.minDistance = 0.4;
  controls.maxDistance = 5;
  controls.maxPolarAngle = Math.PI / 2;
  function setCamera(view) {
    controls.target.set(0.3, 0, 0.75);
    if (view === 'overhead') camera.position.set(0.3, 0, 3.4);
    else camera.position.set(2.35, -1.25, 1.85);
    controls.update();
  }
  setCamera('orbit');

  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(0.8, -0.6, 3.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.6, right: 1.6, top: 1.6, bottom: -1.6, near: 0.5, far: 6 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, 0.85);
  fill.position.set(2, -2, 1.5);
  scene.add(fill);
  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6a6a66, 1.0));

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

  const belt = buildCell(scene);
  const robot = await buildRobot(scene);

  // Cases: a pool of meshes (cardboard, with a strip of tape on top).
  const [l, w, h] = CASE.size;
  const caseGeometry = new RoundedBoxGeometry(l, w, h, 2, 0.006);
  const cardboard = new THREE.MeshStandardMaterial({ color: 0xd2a874, roughness: 0.88, map: cardboardTexture() });
  const tape = new THREE.MeshStandardMaterial({ color: 0xc9b48c, roughness: 0.4 });
  const tapeGeometry = new THREE.BoxGeometry(l + 0.002, 0.05, 0.002);
  // The mass printed on the case: on top beside the tape and on both long
  // sides. Over the robot's rated payload it is printed in red.
  const labelMaterials = new Map();
  function labelMaterial(mass) {
    if (!labelMaterials.has(mass)) {
      const c = document.createElement('canvas');
      c.width = 256;
      c.height = 112;
      const g = c.getContext('2d');
      const over = mass > RATED_PAYLOAD;
      g.fillStyle = over ? '#fbe9e7' : '#f6efe2';
      g.fillRect(4, 4, 248, 104);
      g.strokeStyle = over ? '#b3261e' : '#2b2b2b';
      g.lineWidth = 8;
      g.strokeRect(4, 4, 248, 104);
      g.fillStyle = g.strokeStyle;
      g.font = '800 84px system-ui, sans-serif';
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillText(`${mass} kg`, 128, 60);
      const tex = new THREE.CanvasTexture(c);
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.anisotropy = 4;
      labelMaterials.set(mass, new THREE.MeshStandardMaterial({ map: tex, roughness: 0.8 }));
    }
    return labelMaterials.get(mass);
  }
  const topLabel = new THREE.PlaneGeometry(0.12, 0.052), sideLabel = new THREE.PlaneGeometry(0.2, 0.0875);
  const labelPoses = [
    // [geometry, position, rotation]: top (beside the tape), then the two long sides.
    [topLabel, [0, 0.053, h / 2 + 0.0012], [0, 0, 0]],
    [sideLabel, [0, -w / 2 - 0.0012, 0], [Math.PI / 2, 0, 0]],
    [sideLabel, [0, w / 2 + 0.0012, 0], [Math.PI / 2, 0, Math.PI]],
  ];
  function makeCase() {
    const g = new THREE.Group();
    const box = new THREE.Mesh(caseGeometry, cardboard);
    box.castShadow = box.receiveShadow = true;
    g.add(box);
    const t = new THREE.Mesh(tapeGeometry, tape);
    t.position.z = h / 2;
    g.add(t);
    g.userData.labels = labelPoses.map(([geometry, p, r]) => {
      const m = new THREE.Mesh(geometry, labelMaterial(1));
      m.position.set(...p);
      m.rotation.set(...r, 'ZXY');  // turned about x, then about z
      m.visible = false;
      g.add(m);
      return m;
    });
    scene.add(g);
    return g;
  }
  function setCaseMass(g, mass) {
    for (const m of g.userData.labels) {
      m.material = labelMaterial(mass);
      m.visible = mass != null;
    }
  }

  // Planned TCP path of the current cycle.
  const pathCarry = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ toneMapped: false }));
  const pathReturn = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ toneMapped: false }));
  for (const m of [pathCarry, pathReturn]) { m.frustumCulled = false; scene.add(m); }

  function applyTheme() {
    const style = getComputedStyle(document.body);
    const color = (name) => style.getPropertyValue('--' + name).trim();
    scene.background.set(color('scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('floor'));
    grid.material.color.set(color('floor-grid'));
    pathCarry.material.color.set(color('series'));
    pathReturn.material.color.set(color('return'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();

  function resize() {
    const { clientWidth: cw, clientHeight: ch } = canvas.parentElement;
    renderer.setSize(cw, ch, false);
    camera.aspect = cw / ch;
    camera.fov = THREE.MathUtils.clamp(40 / camera.aspect, 35, 60);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas.parentElement);
  resize();

  let pathVisible = true, activePath = 'carry';
  function updatePathVisibility() {
    pathCarry.visible = pathVisible && activePath === 'carry';
    pathReturn.visible = pathVisible && activePath === 'ret';
  }
  const tube = (pts) => pts.length < 2 ? new THREE.BufferGeometry()
    : new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 200, 0.003, 6);
  return {
    THREE, scene, camera, controls, robot, makeCase, setCaseMass, setCamera, belt,
    setPath(carry, ret) {
      pathCarry.geometry.dispose();
      pathCarry.geometry = tube(carry.map((p) => new THREE.Vector3(...p)));
      pathReturn.geometry.dispose();
      pathReturn.geometry = tube(ret.map((p) => new THREE.Vector3(...p)));
      updatePathVisibility();
    },
    setActivePath(which) { activePath = which; updatePathVisibility(); },
    showPath(v) { pathVisible = v; updatePathVisibility(); },
    render() {
      controls.update();
      renderer.render(scene, camera);
    },
  };
}

function buildCell(scene) {
  const metal = new THREE.MeshStandardMaterial({ color: 0x8a919c, metalness: 0.6, roughness: 0.4 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x2a2e35, metalness: 0.3, roughness: 0.6 });
  const add = (geometry, material, position) => {
    const m = new THREE.Mesh(geometry, material);
    m.position.set(...position);
    m.castShadow = m.receiveShadow = true;
    scene.add(m);
    return m;
  };

  // Pedestal under the robot base.
  const ped = add(new THREE.CylinderGeometry(0.09, 0.11, 0.9144, 48), dark, [0, 0, 0.9144 / 2]);
  ped.rotation.x = Math.PI / 2;
  const plate = add(new THREE.CylinderGeometry(0.2, 0.2, 0.02, 48), metal, [0, 0, 0.01]);
  plate.rotation.x = Math.PI / 2;

  // Belt conveyor along x. The belt texture scrolls while a case comes in.
  const { y, top, width, x0, x1 } = CONVEYOR;
  const len = x1 - x0;
  const beltTexture = beltTextureCanvas();
  beltTexture.repeat.set(len / 0.25, 1);
  const beltMaterial = new THREE.MeshStandardMaterial({ color: 0x3a3e44, roughness: 0.85, map: beltTexture });
  add(new THREE.BoxGeometry(len, width, 0.04), beltMaterial, [(x0 + x1) / 2, y, top - 0.02]);
  const rail = new THREE.MeshStandardMaterial({ color: 0x2f5fa8, metalness: 0.3, roughness: 0.5 });
  for (const side of [-1, 1]) {
    add(new THREE.BoxGeometry(len, 0.02, 0.08), rail, [(x0 + x1) / 2, y + side * (width / 2 + 0.01), top - 0.025]);
    for (let x = x0 + 0.1; x < x1; x += 0.6)
      add(new THREE.BoxGeometry(0.04, 0.04, top - 0.06), metal, [x, y + side * (width / 2 + 0.01), (top - 0.06) / 2]);
  }
  // A stop at the pick position.
  add(new THREE.BoxGeometry(0.02, width, 0.03), metal, [PICK[0] + CASE.size[0] / 2 + 0.012, y, top + 0.015]);

  // Pallet stand and a wooden pallet: deck boards on three stringers.
  const [cx, cy] = PALLET.center;
  const [px, py] = PALLET.size;
  const standTop = PALLET.deck - PALLET.height;
  add(new THREE.BoxGeometry(px + 0.06, py + 0.06, standTop), metal, [cx, cy, standTop / 2]);
  const wood = new THREE.MeshStandardMaterial({ color: 0xc8a77a, roughness: 0.85 });
  const woodDark = new THREE.MeshStandardMaterial({ color: 0xa8865a, roughness: 0.9 });
  const board = 0.02;
  for (const s of [-1, 0, 1])
    add(new THREE.BoxGeometry(0.06, py, PALLET.height - 2 * board), woodDark,
      [cx + s * (px / 2 - 0.03), cy, standTop + board + (PALLET.height - 2 * board) / 2]);
  for (let i = 0; i < 5; ++i) {
    const by = cy - py / 2 + 0.045 + i * (py - 0.09) / 4;
    add(new THREE.BoxGeometry(px, 0.09, board), wood, [cx, by, PALLET.deck - board / 2]);
    if (i % 2 === 0) add(new THREE.BoxGeometry(px, 0.09, board), wood, [cx, by, standTop + board / 2]);
  }
  return beltTexture;
}

function beltTextureCanvas() {
  const c = document.createElement('canvas');
  c.width = 64; c.height = 16;
  const g = c.getContext('2d');
  g.fillStyle = '#6a6e75';
  g.fillRect(0, 0, 64, 16);
  g.fillStyle = '#585c62';
  g.fillRect(0, 0, 6, 16);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

function cardboardTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const g = c.getContext('2d');
  g.fillStyle = '#d0a46e';
  g.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 2500; ++i) {
    const v = 150 + Math.random() * 60;
    g.fillStyle = `rgba(${v + 40}, ${v}, ${v - 50}, 0.22)`;
    g.fillRect(Math.random() * 256, Math.random() * 256, 1 + Math.random() * 3, 1);
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

async function buildRobot(scene) {
  const loader = new GLTFLoader();
  const names = ['base', 'shoulder', 'upperarm', 'forearm', 'wrist1', 'wrist2', 'wrist3'];
  const gltfs = await Promise.all(names.map((n) => loader.loadAsync(`../assets/ur5/${n}.glb`)));
  const links = gltfs.map((g) => {
    const root = new THREE.Group();
    root.matrixAutoUpdate = false;
    root.add(g.scene);
    g.scene.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = o.receiveShadow = true;
        o.material.metalness = Math.min(o.material.metalness ?? 0, 0.3);
        o.material.roughness = Math.max(o.material.roughness ?? 0.5, 0.45);
      }
    });
    scene.add(root);
    return root;
  });

  // Vacuum gripper on the flange: column, plate, four bellows cups. The cup
  // faces are at the TCP. Cups light up with their load.
  const tool = new THREE.Group();
  tool.matrixAutoUpdate = false;
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x24272d, metalness: 0.4, roughness: 0.5 });
  const alu = new THREE.MeshStandardMaterial({ color: 0xb8bec8, metalness: 0.8, roughness: 0.3 });
  const zCyl = (r0, r1, h, z, mat, x = 0, y = 0) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r1, r0, h, 28), mat);
    m.rotation.x = Math.PI / 2;
    m.position.set(x, y, z + h / 2);
    m.castShadow = true;
    tool.add(m);
    return m;
  };
  zCyl(0.0375, 0.0375, 0.03, 0, darkMat);
  zCyl(0.022, 0.022, 0.12, 0.03, alu);
  const plateZ = TCP_OFFSET - 0.055;
  const plate = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.13, 0.012), alu);
  plate.position.z = plateZ;
  plate.castShadow = true;
  tool.add(plate);
  const cups = GRIPPER.cups.map(([x, y]) => {
    const mat = new THREE.MeshStandardMaterial({ color: 0x1a1a1a, roughness: 0.9, emissive: 0x000000 });
    zCyl(0.006, 0.006, 0.02, plateZ + 0.006, darkMat, x, y);
    for (let k = 0; k < 3; ++k) zCyl(0.012, GRIPPER.cupRadius, 0.008, plateZ + 0.026 + k * 0.008, mat, x, y);
    return mat;
  });
  scene.add(tool);

  const tcp = new THREE.Matrix4();
  return {
    tool,
    // Sets the joints; returns the TCP pose (three.js matrix).
    setConfiguration(q) {
      const { links: poses, flange, tcp: T } = linkPoses(q);
      for (let i = 0; i < links.length; ++i) {
        links[i].matrix.set(...poses[i]);
        links[i].matrixWorldNeedsUpdate = true;
      }
      tool.matrix.set(...flange);
      tool.matrixWorldNeedsUpdate = true;
      return tcp.set(...T);
    },
    // Cup load (0 to 1 and over): dark to amber to red.
    setCupLoad(loads) {
      cups.forEach((m, i) => {
        const v = Math.min(1.2, loads ? loads[i] : 0);
        m.emissive.setRGB(Math.max(0, v - 0.4) * 1.0, Math.max(0, v - 0.4) * 0.35 * (v < 1 ? 1 : 0.2), 0);
      });
    },
  };
}

// three.js scene of the inspection cell: a UR5 on its pedestal with a
// machine-vision camera, an inspection table and a circuit board in a
// fixture. Also renders what the camera sees at each trigger, with the
// motion blur of the exposure.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { linkPoses, CAMERA_MOUNT } from './robot.js';
import { TABLE, BOARD, BOARD_TOP, PARTS, SENSOR, INTRINSICS, onBoard } from './cell.js';
import { createBoardTexture } from './board.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const PEDESTAL = 0.9144;

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.5, 8);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.9;

  const camera = new THREE.PerspectiveCamera(35, 1, 0.02, 60);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.minDistance = 0.2;
  controls.maxDistance = 6;
  controls.maxPolarAngle = Math.PI / 2;
  function setCamera(view) {
    if (view === 'closeup') {
      controls.target.set(BOARD.center[0] - 0.06, 0.02, BOARD_TOP + 0.12);
      camera.position.set(BOARD.center[0] + 0.62, -0.42, BOARD_TOP + 0.6);
    } else {
      controls.target.set(0.5, 0.2, 0.9);
      camera.position.set(1.45, -1.05, 1.5);
    }
    controls.update();
  }
  setCamera('orbit');

  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(0.8, -0.7, 3.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.4, right: 1.4, top: 1.4, bottom: -1.4, near: 0.5, far: 6 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, 0.8);
  fill.position.set(2.2, -2, 1.5);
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

  buildCell(scene, renderer);
  const robot = await buildRobot(scene);

  // Planned camera path.
  const path = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ toneMapped: false, transparent: true, opacity: 0.85 }));
  path.frustumCulled = false;
  scene.add(path);

  // Capture markers: a small frustum at each trigger pose and the image's
  // footprint on the board, sharp (green) or blurred (red).
  const markers = new THREE.Group();
  scene.add(markers);

  function applyTheme() {
    const style = getComputedStyle(document.body);
    const color = (name) => style.getPropertyValue('--' + name).trim();
    scene.background.set(color('scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('floor'));
    grid.material.color.set(color('floor-grid'));
    path.material.color.set(color('series'));
    for (const m of markers.children) m.material.color.set(color(m.userData.blurred ? 'blurred' : 'sharp'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();

  function resize() {
    const { clientWidth: cw, clientHeight: ch } = canvas.parentElement;
    renderer.setSize(cw, ch, false);
    camera.aspect = cw / ch;
    camera.fov = THREE.MathUtils.clamp(40 / camera.aspect, 32, 60);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas.parentElement);
  resize();

  // ---------------------------------------------------------------------------
  // What the camera sees: the scene from the camera frame (z forward, y down)
  // averaged over sub-frames across the exposure. Two images: the whole
  // field of view, scaled down, and a detail at the centre of the sensor at
  // full resolution, where the blur shows. The detail is the part of the
  // image with the most edges (in a sharp render, so that it is the same
  // place whatever the motion).
  const OVERVIEW = { w: 306, h: 256, subframes: 4 };
  const SHARP = { w: 306, h: 256, subframes: 1 };
  const DETAIL = { w: 160, h: 134, subframes: 16 };
  const shot = new THREE.PerspectiveCamera(2 * Math.atan(SENSOR.height / 2 / INTRINSICS.fy) * 180 / Math.PI,
    SENSOR.width / SENSOR.height, 0.03, 3);
  shot.matrixAutoUpdate = false;
  const ring = new THREE.PointLight(0xffffff, 0.6, 0.8, 1.2);
  shot.add(ring);
  scene.add(shot);
  const targets = new Map();
  const flip = new THREE.Matrix4().makeScale(1, -1, -1);
  const camT = new THREE.Matrix4();
  // crop: { x, y } top-left of a full-resolution crop on the sensor (null: the whole image).
  function render(q, qd, exposure, size, crop) {
    const { w, h, subframes } = size;
    if (!targets.has(size)) targets.set(size, { rt: new THREE.WebGLRenderTarget(w, h, { samples: 4 }), px: new Uint8Array(w * h * 4) });
    const { rt, px } = targets.get(size);
    if (crop) shot.setViewOffset(SENSOR.width, SENSOR.height, crop.x, crop.y, w, h);
    else shot.clearViewOffset();
    const acc = new Float32Array(w * h * 3);
    const qq = new Array(q.length);
    for (let k = 0; k < subframes; ++k) {
      const dt = exposure * ((k + 0.5) / subframes - 0.5);
      for (let j = 0; j < q.length; ++j) qq[j] = q[j] + qd[j] * dt;
      camT.set(...linkPoses(qq).camera).multiply(flip);
      shot.matrix.copy(camT);
      shot.matrixWorldNeedsUpdate = true;
      shot.updateMatrixWorld(true);
      renderer.setRenderTarget(rt);
      renderer.render(scene, shot);
      renderer.readRenderTargetPixels(rt, 0, 0, w, h, px);
      for (let i = 0, n = w * h; i < n; ++i) {
        acc[3 * i] += px[4 * i];
        acc[3 * i + 1] += px[4 * i + 1];
        acc[3 * i + 2] += px[4 * i + 2];
      }
    }
    // Render targets are bottom-up.
    const img = new ImageData(w, h);
    for (let y = 0; y < h; ++y)
      for (let x = 0; x < w; ++x) {
        const s = 3 * ((h - 1 - y) * w + x), d = 4 * (y * w + x);
        img.data[d] = acc[s] / subframes;
        img.data[d + 1] = acc[s + 1] / subframes;
        img.data[d + 2] = acc[s + 2] / subframes;
        img.data[d + 3] = 255;
      }
    return img;
  }
  // Top-left (sensor px) of the DETAIL-sized window with the most edges,
  // within the middle of the image.
  function busiest(img) {
    const { width: w, height: h, data } = img;
    const k = w / SENSOR.width;
    const bw = Math.round(DETAIL.w * k), bh = Math.round(DETAIL.h * k);
    const lum = (x, y) => { const i = 4 * (y * w + x); return 0.3 * data[i] + 0.59 * data[i + 1] + 0.11 * data[i + 2]; };
    const grad = new Float32Array(w * h);
    for (let y = 1; y < h - 1; ++y)
      for (let x = 1; x < w - 1; ++x) grad[y * w + x] = Math.abs(lum(x + 1, y) - lum(x - 1, y)) + Math.abs(lum(x, y + 1) - lum(x, y - 1));
    let best = -1, bx = (w - bw) / 2, by = (h - bh) / 2;
    for (let y = Math.round(0.2 * h); y + bh <= Math.round(0.8 * h); y += 2)
      for (let x = Math.round(0.2 * w); x + bw <= Math.round(0.8 * w); x += 2) {
        let e = 0;
        for (let j = 0; j < bh; ++j) for (let i = 0; i < bw; ++i) e += grad[(y + j) * w + x + i];
        if (e > best) { best = e; bx = x; by = y; }
      }
    return { x: Math.round(bx / k), y: Math.round(by / k) };
  }

  // q, qd at the trigger; exposure [s]. Returns { overview, detail } ImageData
  // and the detail's place on the sensor (crop: top-left, px).
  function capture(q, qd, exposure) {
    const background = scene.background, fog = scene.fog;
    scene.background = new THREE.Color(0x111111);
    scene.fog = null;
    robot.setVisible(false);
    path.visible = markers.visible = false;
    const sharp = render(q, q.map(() => 0), 0, SHARP, null);
    const crop = busiest(sharp);
    const out = { overview: render(q, qd, exposure, OVERVIEW, null), detail: render(q, qd, exposure, DETAIL, crop), crop };
    renderer.setRenderTarget(null);
    scene.background = background;
    scene.fog = fog;
    robot.setVisible(true);
    path.visible = markers.visible = showPath;
    return out;
  }

  let showPath = true;
  let lastFlash = -1;
  return {
    THREE, scene, camera, controls, robot, setCamera, applyTheme, capture, overview: OVERVIEW, detail: DETAIL,
    // pts: Float32Array of xyz.
    setPath(pts) {
      path.geometry.dispose();
      path.geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
      applyTheme();
    },
    // shots: [{ pose (row-major 4x4 of the camera frame), points (board), blurred }].
    setMarkers(shots) {
      for (const m of [...markers.children]) { markers.remove(m); m.geometry.dispose(); m.material.dispose(); }
      for (const s of shots) {
        const T = s.pose;
        const o = [T[3], T[7], T[11]];
        const frustum = [];
        const corners = [s.points[0], s.points[2], s.points[8], s.points[6]];
        // Short frustum: 3 cm toward each footprint corner.
        const tip = corners.map((p) => {
          const d = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
          const n = Math.hypot(...d);
          return o.map((v, k) => v + 0.03 * d[k] / n);
        });
        for (let k = 0; k < 4; ++k) frustum.push(...o, ...tip[k], ...tip[k], ...tip[(k + 1) % 4]);
        const lines = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(frustum, 3)),
          new THREE.LineBasicMaterial({ toneMapped: false }));
        lines.userData.blurred = s.blurred;
        markers.add(lines);
        const foot = [];
        for (let k = 0; k < 4; ++k) foot.push(...corners[k].map((v, j) => (j === 2 ? v + 0.0004 : v)), ...corners[(k + 1) % 4].map((v, j) => (j === 2 ? v + 0.0004 : v)));
        const fp = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(foot, 3)),
          new THREE.LineBasicMaterial({ toneMapped: false, transparent: true, opacity: 0.55 }));
        fp.userData.blurred = s.blurred;
        markers.add(fp);
      }
      applyTheme();
    },
    showPath(v) { showPath = v; path.visible = markers.visible = v; },
    // The ring light flashes at a trigger.
    flash() { lastFlash = performance.now(); },
    render(time) {
      controls.update();
      robot.setFlash(Math.max(0, 1 - (time - lastFlash) / 180));
      renderer.render(scene, camera);
    },
  };
}

function shadowed(m) {
  m.castShadow = m.receiveShadow = true;
  return m;
}

function buildCell(scene, renderer) {
  const dark = new THREE.MeshStandardMaterial({ color: 0x2a2e35, metalness: 0.3, roughness: 0.6 });
  const steel = new THREE.MeshStandardMaterial({ color: 0x5b6068, metalness: 0.55, roughness: 0.45 });
  const add = (geometry, material, position, parent = scene) => {
    const m = shadowed(new THREE.Mesh(geometry, material));
    m.position.set(...position);
    parent.add(m);
    return m;
  };

  // Pedestal under the robot base.
  const ped = add(new THREE.CylinderGeometry(0.09, 0.11, PEDESTAL, 48), dark, [0, 0, PEDESTAL / 2]);
  ped.rotation.x = Math.PI / 2;
  const plate = add(new THREE.CylinderGeometry(0.2, 0.2, 0.02, 48), steel, [0, 0, 0.01]);
  plate.rotation.x = Math.PI / 2;

  // Inspection table: a light top on four legs.
  const [cx, cy] = TABLE.center, [sx, sy] = TABLE.size;
  add(new THREE.BoxGeometry(sx, sy, TABLE.thickness),
    new THREE.MeshStandardMaterial({ color: 0x9aa3ab, roughness: 0.7 }), [cx, cy, TABLE.top - TABLE.thickness / 2]);
  // Anti-static mat on the table.
  const mat = add(new THREE.BoxGeometry(sx - 0.06, sy - 0.06, 0.002), new THREE.MeshStandardMaterial({ color: 0x4d6273, roughness: 0.92 }), [cx, cy, TABLE.top]);
  mat.castShadow = false;
  const legH = TABLE.top - TABLE.thickness;
  for (const dx of [-1, 1]) for (const dy of [-1, 1])
    add(new THREE.BoxGeometry(0.04, 0.04, legH), steel, [cx + dx * (sx / 2 - 0.05), cy + dy * (sy / 2 - 0.05), legH / 2]);

  // Fixture: two rails along x holding the board by its long edges.
  const [bx, by] = BOARD.size;
  const railH = BOARD.center[2] - TABLE.top;
  const alu = new THREE.MeshStandardMaterial({ color: 0xa9b0b8, metalness: 0.7, roughness: 0.35 });
  for (const side of [-1, 1]) {
    add(new THREE.BoxGeometry(bx + 0.06, 0.018, railH + 0.004), alu, [BOARD.center[0], BOARD.center[1] + side * (by / 2 + 0.005), TABLE.top + (railH + 0.004) / 2]);
  }
  add(new THREE.BoxGeometry(0.012, by + 0.04, railH - 0.01), alu, [BOARD.center[0] - bx / 2 - 0.02, BOARD.center[1], TABLE.top + (railH - 0.01) / 2]);

  // The board.
  const tex = createBoardTexture();
  tex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const boardMats = [
    new THREE.MeshStandardMaterial({ color: 0xcfcfa6, roughness: 0.6 }),
    new THREE.MeshStandardMaterial({ map: tex, roughness: 0.62, metalness: 0, envMapIntensity: 0.5 }),
  ];
  const board = new THREE.Mesh(new THREE.BoxGeometry(bx, by, BOARD.thickness), [boardMats[0], boardMats[0], boardMats[0], boardMats[0], boardMats[1], boardMats[0]]);
  board.position.set(BOARD.center[0], BOARD.center[1], BOARD.center[2] + BOARD.thickness / 2);
  board.receiveShadow = true;
  scene.add(board);

  for (const p of PARTS) buildPart(scene, p);
}

// ---------------------------------------------------------------------------
// Parts on the board.

const MAT = {
  black: new THREE.MeshStandardMaterial({ color: 0x1b1c1f, roughness: 0.55 }),
  plastic: new THREE.MeshStandardMaterial({ color: 0x141414, roughness: 0.7 }),
  pin: new THREE.MeshStandardMaterial({ color: 0xd8b25a, metalness: 0.9, roughness: 0.28 }),
  lead: new THREE.MeshStandardMaterial({ color: 0xc8ccd2, metalness: 0.9, roughness: 0.3 }),
  can: new THREE.MeshStandardMaterial({ color: 0xc9ced6, metalness: 0.85, roughness: 0.32 }),
  green: new THREE.MeshStandardMaterial({ color: 0x2f8a4c, roughness: 0.6 }),
  grey: new THREE.MeshStandardMaterial({ color: 0x3b3f45, roughness: 0.5 }),
};

function markingTexture(lines, w, h, bg = '#1b1c1f', fg = '#c9c9c9') {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const g = c.getContext('2d');
  g.fillStyle = bg;
  g.fillRect(0, 0, w, h);
  g.fillStyle = fg;
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  const size = h / (lines.length + 4);
  g.font = `600 ${size}px ui-monospace, monospace`;
  lines.forEach((t, i) => g.fillText(t, w / 2, h / 2 + (i - (lines.length - 1) / 2) * size * 1.25));
  g.beginPath();
  g.arc(size * 0.7, size * 0.7, size * 0.28, 0, 2 * Math.PI);
  g.fill();
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function buildPart(scene, p) {
  const group = new THREE.Group();
  group.position.set(...onBoard(p.at[0], p.at[1]));
  scene.add(group);
  const box = (sx, sy, sz, mat, x = 0, y = 0, z = 0) => {
    const m = shadowed(new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat));
    m.position.set(x, y, z + sz / 2);
    group.add(m);
    return m;
  };
  const topMarked = (sx, sy, sz, lines, res = 256) => {
    const top = new THREE.MeshStandardMaterial({ map: markingTexture(lines, res, Math.round(res * sy / sx)), roughness: 0.5 });
    const m = shadowed(new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), [MAT.black, MAT.black, MAT.black, MAT.black, top, MAT.black]));
    m.position.z = sz / 2;
    group.add(m);
    return m;
  };
  const [sx, sy] = p.size ?? [0, 0];
  switch (p.kind) {
    case 'bga': {
      topMarked(sx, sy, p.h - 0.0006, ['VGM-7', 'A3 2641', 'TAIWAN'], 1024).position.z += 0.0006;
      box(sx * 0.96, sy * 0.96, 0.0006, MAT.lead);
      break;
    }
    case 'qfp':
    case 'soic': {
      const quad = p.kind === 'qfp';
      topMarked(sx, sy, p.h, quad ? ['STM32F407', 'VGT6  2648'] : ['LM358'], quad ? 1024 : 256);
      const n = quad ? 25 : 8, pitch = quad ? 0.0008 : 0.00127;
      for (let i = 0; i < n; ++i) {
        const u = (i - (n - 1) / 2) * pitch;
        box(0.0012, 0.0003, 0.0004, MAT.lead, sx / 2 + 0.0005, u);
        box(0.0012, 0.0003, 0.0004, MAT.lead, -sx / 2 - 0.0005, u);
        if (quad) {
          box(0.0003, 0.0012, 0.0004, MAT.lead, u, sy / 2 + 0.0005);
          box(0.0003, 0.0012, 0.0004, MAT.lead, u, -sy / 2 - 0.0005);
        }
      }
      break;
    }
    case 'header': {
      box(sx, sy, 0.0025, MAT.plastic);
      const n = 20, pitch = sy / n;
      const pins = new THREE.InstancedMesh(new THREE.BoxGeometry(0.00064, 0.00064, p.h), MAT.pin, 2 * n);
      const m = new THREE.Matrix4();
      for (let i = 0; i < n; ++i)
        for (const r of [0, 1]) {
          m.makeTranslation((r - 0.5) * 0.00254, (i - (n - 1) / 2) * pitch, p.h / 2);
          pins.setMatrixAt(2 * i + r, m);
        }
      pins.castShadow = true;
      group.add(pins);
      break;
    }
    case 'rj45': {
      box(sx, sy, p.h, MAT.can);
      box(sx * 0.7, 0.001, p.h * 0.55, MAT.plastic, 0, -sy / 2, p.h * 0.15);
      box(0.003, 0.0012, 0.002, new THREE.MeshStandardMaterial({ color: 0x30d158, emissive: 0x30d158, emissiveIntensity: 0.6 }), -sx * 0.3, -sy / 2, p.h * 0.8);
      break;
    }
    case 'usb': {
      box(sx, sy, p.h, MAT.can);
      box(sx * 0.8, 0.001, p.h * 0.4, MAT.plastic, 0, -sy / 2, p.h * 0.3);
      break;
    }
    case 'terminal': {
      box(sx, sy, p.h, MAT.green);
      for (let i = 0; i < 4; ++i) {
        const s = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(0.0016, 0.0016, 0.001, 20), MAT.lead));
        s.rotation.x = Math.PI / 2;
        s.position.set((i - 1.5) * (sx / 4), 0, p.h + 0.0005);
        group.add(s);
        box(0.0028, 0.0004, 0.0003, MAT.grey, (i - 1.5) * (sx / 4), 0, p.h + 0.001);
      }
      break;
    }
    case 'cap': {
      const can = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(p.r, p.r, p.h, 32), MAT.can));
      can.rotation.x = Math.PI / 2;
      can.position.z = p.h / 2;
      group.add(can);
      const sleeve = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(p.r * 1.02, p.r * 1.02, p.h * 0.9, 32, 1, true),
        new THREE.MeshStandardMaterial({ color: 0x1f3d8f, roughness: 0.4 })));
      sleeve.rotation.x = Math.PI / 2;
      sleeve.position.z = p.h * 0.45;
      group.add(sleeve);
      box(p.r * 1.4, 0.0003, 0.00015, MAT.grey, 0, 0, p.h);
      box(0.0003, p.r * 1.4, 0.00015, MAT.grey, 0, 0, p.h);
      break;
    }
    case 'inductor': topMarked(sx, sy, p.h, ['4R7'], 256); break;
    case 'crystal': {
      const m = shadowed(new THREE.Mesh(new RoundedBoxGeometry(sx, sy, p.h, 2, sy / 2.2), MAT.can));
      m.position.z = p.h / 2;
      group.add(m);
      break;
    }
    default: break;
  }
}

// ---------------------------------------------------------------------------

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

  // Camera on the flange: adapter plate, body, lens and a ring light.
  const tool = new THREE.Group();
  tool.matrixAutoUpdate = false;
  const { plate, body, lens, ring } = CAMERA_MOUNT;
  const black = new THREE.MeshStandardMaterial({ color: 0x1d1f23, metalness: 0.3, roughness: 0.5 });
  const blue = new THREE.MeshStandardMaterial({ color: 0x2b5fa8, metalness: 0.35, roughness: 0.45 });
  const alu = new THREE.MeshStandardMaterial({ color: 0xb8bec8, metalness: 0.8, roughness: 0.3 });
  const zCyl = (r0, r1, h, z, mat) => {
    const m = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(r1, r0, h, 32), mat));
    m.rotation.x = Math.PI / 2;
    m.position.z = z + h / 2;
    tool.add(m);
    return m;
  };
  zCyl(0.0375, 0.0375, plate, 0, alu);
  const cam = shadowed(new THREE.Mesh(new RoundedBoxGeometry(0.044, 0.044, body, 2, 0.004), blue));
  cam.position.z = plate + body / 2;
  tool.add(cam);
  zCyl(0.017, 0.017, lens, plate + body, black);
  const glow = new THREE.MeshStandardMaterial({ color: 0xf2f4f6, emissive: 0xffffff, emissiveIntensity: 0, roughness: 0.3 });
  const ringMesh = shadowed(new THREE.Mesh(new THREE.TorusGeometry(0.027, 0.006, 12, 40), glow));
  ringMesh.position.z = plate + body + lens - ring / 2;
  tool.add(ringMesh);
  const flashLight = new THREE.PointLight(0xffffff, 0, 0.6, 1.5);
  flashLight.position.z = plate + body + lens + 0.01;
  tool.add(flashLight);
  scene.add(tool);

  return {
    tool,
    setConfiguration(q) {
      const { links: poses, flange } = linkPoses(q);
      for (let i = 0; i < links.length; ++i) {
        links[i].matrix.set(...poses[i]);
        links[i].matrixWorldNeedsUpdate = true;
      }
      tool.matrix.set(...flange);
      tool.matrixWorldNeedsUpdate = true;
    },
    setVisible(v) {
      for (const l of links) l.visible = v;
      tool.visible = v;
    },
    setFlash(f) {
      glow.emissiveIntensity = 0.15 + 2.5 * f;
      flashLight.intensity = 3 * f;
    },
  };
}

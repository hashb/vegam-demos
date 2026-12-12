// three.js scene: work cell, UR5 with a suction tool, totes and items.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { UR5_CHAIN, linkPoses, TCP_OFFSET } from './kinematics.js';
import { TOTE, TOTES, obstacles } from './cell.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

// Row-major 4x4 (kinematics.js) to a three.js matrix.
export function toMatrix4(T, m = new THREE.Matrix4()) {
  return m.set(...T);
}

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 2.9, 6);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.9;

  const camera = new THREE.PerspectiveCamera(35, 1, 0.05, 50);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.minDistance = .35;
  controls.maxDistance = 4.5;
  controls.maxPolarAngle = Math.PI / 2;
  function setCamera(view) {
    controls.target.set(.30, 0, .95);
    if (view === 'overhead') camera.position.set(.30, 0, 3.15);
    else camera.position.set(2.12, -.99, 1.9);
    controls.update();
  }
  setCamera('orbit');

  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(0.8, -0.6, 3.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 6 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, .85);
  fill.position.set(2, -2, 1.5);
  scene.add(fill);
  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6a6a66, 1.0));

  // Floor.
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12),
    new THREE.MeshStandardMaterial({ roughness: 0.94 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(12, 48, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = .33;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const carton = buildCell(scene);
  const robot = await buildRobot(scene);

  // Planned TCP path (updated per cycle).
  const pathLine = new THREE.Mesh(new THREE.BufferGeometry(),
    new THREE.MeshBasicMaterial({ toneMapped: false }));
  pathLine.frustumCulled = false;
  scene.add(pathLine);
  const pathCarry = new THREE.Mesh(new THREE.BufferGeometry(),
    new THREE.MeshBasicMaterial({ toneMapped: false }));
  pathCarry.frustumCulled = false;
  scene.add(pathCarry);
  const keyPoints = new THREE.Points(new THREE.BufferGeometry(),
    new THREE.PointsMaterial({ size: 4, sizeAttenuation: false, toneMapped: false }));
  keyPoints.frustumCulled = false;
  scene.add(keyPoints);

  // Chosen contact point of the next grasp: a ring on the item's surface.
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.016, 0.022, 40),
    new THREE.MeshBasicMaterial({ color: 0x4d8dff, side: THREE.DoubleSide, transparent: true, opacity: 0.95, depthTest: false }));
  ring.renderOrder = 10;
  ring.visible = false;
  scene.add(ring);

  function applyTheme() {
    const style = getComputedStyle(document.body);
    const color = name => style.getPropertyValue('--' + name).trim();
    scene.background.set(color('scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('floor'));
    grid.material.color.set(color('floor-grid'));
    pathLine.material.color.set(color('return'));
    pathCarry.material.color.set(color('series'));
    keyPoints.material.color.set(color('text'));
    ring.material.color.set(color('vegam'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();

  function resize() {
    const { clientWidth: w, clientHeight: h } = canvas.parentElement;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    // Keep both bins in frame on narrow screens.
    camera.fov = THREE.MathUtils.clamp(40 / camera.aspect, 35, 60);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas.parentElement);
  resize();

  return {
    THREE, scene, camera, renderer, controls, robot, carton, setCamera,
    applyTheme,
    setPath(points, carryPoints, keys) {
      const tube = pts => pts.length < 2 ? new THREE.BufferGeometry() :
        new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 180, .0032, 6);
      pathLine.geometry.dispose();
      pathLine.geometry = tube(points.slice(Math.max(0, carryPoints.length - 1)));
      pathCarry.geometry.dispose();
      pathCarry.geometry = tube(carryPoints);
      keyPoints.geometry.dispose();
      keyPoints.geometry = new THREE.BufferGeometry().setFromPoints(keys);
    },
    setGraspMarker(point, normal) {
      if (!point) { ring.visible = false; return; }
      ring.visible = true;
      ring.position.set(point[0] + normal[0] * 0.002, point[1] + normal[1] * 0.002, point[2] + normal[2] * 0.002);
      ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(...normal));
    },
    showPath(v) { pathLine.visible = pathCarry.visible = keyPoints.visible = v; },
    render() {
      controls.update();
      renderer.render(scene, camera);
    },
  };
}

function buildCell(scene) {
  const metal = new THREE.MeshStandardMaterial({ color: 0x8a919c, metalness: 0.6, roughness: 0.4 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x2a2e35, metalness: 0.3, roughness: 0.6 });
  const panel = new THREE.MeshPhysicalMaterial({ color: 0xbfd4ff, transparent: true, opacity: 0.18,
    roughness: 0.1, metalness: 0, side: THREE.DoubleSide, depthWrite: false });

  // Pedestal.
  const ped = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.11, 0.9144, 48), dark);
  ped.rotation.x = Math.PI / 2;
  ped.position.z = 0.9144 / 2;
  ped.castShadow = ped.receiveShadow = true;
  scene.add(ped);
  const plate = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.2, 0.02, 48), metal);
  plate.rotation.x = Math.PI / 2;
  plate.position.z = 0.01;
  scene.add(plate);

  // Source: a plastic tote on a stand. Target: an open shipping carton on a
  // roller conveyor (it ships when the tote is empty).
  const cartonGroup = new THREE.Group();
  for (const [key, t] of Object.entries(TOTES)) {
    const [cx, cy] = t.center;
    const [ix, iy, d] = TOTE.inner;
    const w = TOTE.wall;
    const z0 = t.top - TOTE.floor;
    const isCarton = key === 'target';
    const mat = isCarton
      ? new THREE.MeshStandardMaterial({ color: 0xc49a63, roughness: 0.9, map: cardboardTexture() })
      : new THREE.MeshStandardMaterial({ color: t.color, roughness: 0.55 });
    const parent = isCarton ? cartonGroup : scene;
    if (isCarton) buildConveyor(scene, cx, cy, z0, metal, dark);
    else {
      const stand = new THREE.Mesh(new THREE.BoxGeometry(ix + 2 * w + 0.04, iy + 2 * w + 0.04, z0), metal);
      stand.position.set(cx, cy, z0 / 2);
      stand.castShadow = stand.receiveShadow = true;
      scene.add(stand);
    }
    const ww = isCarton ? 0.005 : w;  // cardboard is thin
    const parts = [
      [[cx, cy, z0 + TOTE.floor / 2], [ix + 2 * ww, iy + 2 * ww, TOTE.floor]],
      [[cx + ix / 2 + ww / 2, cy, t.top + d / 2], [ww, iy + 2 * ww, d]],
      [[cx - ix / 2 - ww / 2, cy, t.top + d / 2], [ww, iy + 2 * ww, d]],
      [[cx, cy + iy / 2 + ww / 2, t.top + d / 2], [ix, ww, d]],
      [[cx, cy - iy / 2 - ww / 2, t.top + d / 2], [ix, ww, d]],
    ];
    for (const [c, sz] of parts) {
      const g = isCarton ? new THREE.BoxGeometry(...sz) : new RoundedBoxGeometry(sz[0], sz[1], sz[2], 2, 0.004);
      const m = new THREE.Mesh(g, mat);
      m.position.set(...c);
      m.castShadow = m.receiveShadow = true;
      parent.add(m);
    }
    if (isCarton) {
      // Open flaps, folded out and down a little.
      const rim = t.top + d;
      const flaps = [
        { len: iy / 2, width: ix, pos: [cx, cy + iy / 2 + ww, rim], axis: 'x', dir: 1 },
        { len: iy / 2, width: ix, pos: [cx, cy - iy / 2 - ww, rim], axis: 'x', dir: -1 },
        { len: ix / 2.2, width: iy, pos: [cx + ix / 2 + ww, cy, rim], axis: 'y', dir: 1 },
        { len: ix / 2.2, width: iy, pos: [cx - ix / 2 - ww, cy, rim], axis: 'y', dir: -1 },
      ];
      for (const f of flaps) {
        const g = new THREE.BoxGeometry(f.axis === 'x' ? f.width : f.len, f.axis === 'x' ? f.len : f.width, 0.004);
        g.translate(f.axis === 'x' ? 0 : (f.dir * f.len) / 2, f.axis === 'x' ? (f.dir * f.len) / 2 : 0, 0);
        const m = new THREE.Mesh(g, mat);
        m.position.set(...f.pos);
        const ang = -0.35 * f.dir;
        if (f.axis === 'x') m.rotation.x = -ang; else m.rotation.y = ang;
        m.castShadow = true;
        cartonGroup.add(m);
      }
      // Packing tape strip on a flap edge for some visual detail.
    }
  }
  scene.add(cartonGroup);

  // Divider (transparent panel with a frame), mast and camera.
  for (const b of obstacles()) {
    if (!['divider', 'mast', 'camera-arm', 'camera'].includes(b.name)) continue;
    const mat = b.name === 'divider' ? panel : b.name === 'camera' ? dark : metal;
    const m = new THREE.Mesh(new THREE.BoxGeometry(2 * b.h[0], 2 * b.h[1], 2 * b.h[2]), mat);
    m.position.set(...b.c);
    m.castShadow = b.name !== 'divider';
    m.receiveShadow = true;
    scene.add(m);
    if (b.name === 'divider') {
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry),
        new THREE.LineBasicMaterial({ color: 0x9fb6e0 }));
      edges.position.copy(m.position);
      scene.add(edges);
    }
    if (b.name === 'camera') {
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.02, 24),
        new THREE.MeshStandardMaterial({ color: 0x111111, metalness: 0.9, roughness: 0.2 }));
      lens.rotation.x = Math.PI / 2;
      lens.position.set(b.c[0], b.c[1], b.c[2] - b.h[2] - 0.008);
      scene.add(lens);
    }
  }
  return cartonGroup;
}

function cardboardTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const g = c.getContext('2d');
  g.fillStyle = '#c9a06a';
  g.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 2500; ++i) {
    const v = 150 + Math.random() * 60;
    g.fillStyle = `rgba(${v + 40}, ${v}, ${v - 50}, 0.25)`;
    g.fillRect(Math.random() * 256, Math.random() * 256, 1 + Math.random() * 3, 1);
  }
  for (let y = 0; y < 256; y += 6) {
    g.fillStyle = 'rgba(120, 85, 40, 0.06)';
    g.fillRect(0, y, 256, 2);
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

// Roller conveyor along x under the carton.
function buildConveyor(scene, cx, cy, top, metal, dark) {
  const x0 = cx - 1.0, x1 = cx + 1.6, width = 0.46;
  const len = x1 - x0;
  const roller = new THREE.MeshStandardMaterial({ color: 0xc9ced6, metalness: 0.85, roughness: 0.25 });
  const rail = new THREE.MeshStandardMaterial({ color: 0x2f5fa8, metalness: 0.3, roughness: 0.5 });
  const g = new THREE.CylinderGeometry(0.022, 0.022, width - 0.02, 16);
  const n = Math.floor(len / 0.06);
  const rollers = new THREE.InstancedMesh(g, roller, n);
  const m = new THREE.Matrix4();
  for (let i = 0; i < n; ++i) {
    m.makeTranslation(x0 + 0.03 + i * 0.06, cy, top - 0.022);
    rollers.setMatrixAt(i, m);
  }
  rollers.castShadow = rollers.receiveShadow = true;
  scene.add(rollers);
  for (const side of [-1, 1]) {
    const r = new THREE.Mesh(new THREE.BoxGeometry(len, 0.02, 0.09), rail);
    r.position.set((x0 + x1) / 2, cy + side * (width / 2 + 0.01), top - 0.03);
    r.castShadow = r.receiveShadow = true;
    scene.add(r);
    for (let x = x0 + 0.1; x < x1; x += 0.7) {
      const leg = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.04, top - 0.07), metal);
      leg.position.set(x, cy + side * (width / 2 + 0.01), (top - 0.07) / 2);
      leg.castShadow = true;
      scene.add(leg);
    }
  }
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
        if (o.material) {
          o.material.metalness = Math.min(o.material.metalness ?? 0, 0.3);
          o.material.roughness = Math.max(o.material.roughness ?? 0.5, 0.45);
        }
      }
    });
    scene.add(root);
    return root;
  });

  // Suction tool on the flange (tool0): FT sensor, tube, bellows cup.
  const tool = new THREE.Group();
  tool.matrixAutoUpdate = false;
  const dark = new THREE.MeshStandardMaterial({ color: 0x24272d, metalness: 0.4, roughness: 0.5 });
  const alu = new THREE.MeshStandardMaterial({ color: 0xb8bec8, metalness: 0.8, roughness: 0.3 });
  const rubber = new THREE.MeshStandardMaterial({ color: 0x1a1a1a, roughness: 0.9 });
  const zCyl = (r0, r1, h, z, mat, seg = 32) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r1, r0, h, seg), mat);
    m.rotation.x = Math.PI / 2;  // cylinder axis y -> z
    m.position.z = z + h / 2;
    m.castShadow = true;
    tool.add(m);
    return m;
  };
  zCyl(0.0375, 0.0375, 0.035, 0, dark);              // FT sensor
  zCyl(0.03, 0.022, 0.02, 0.035, alu);               // adapter
  zCyl(0.014, 0.014, 0.12, 0.055, dark);             // tube
  zCyl(0.016, 0.016, 0.012, 0.175, dark);            // fitting
  for (let k = 0; k < 3; ++k) zCyl(0.012, 0.019, 0.008, 0.187 + k * 0.008, rubber);  // bellows
  const cup = zCyl(0.019, 0.024, 0.004, TCP_OFFSET - 0.004, rubber);
  cup.name = 'cup';
  scene.add(tool);

  // Collision spheres of VAMP's model (toggle).
  const spheres = new THREE.Group();
  spheres.visible = false;
  scene.add(spheres);

  const m = new THREE.Matrix4();
  return {
    links,
    tool,
    spheres,
    setConfiguration(q) {
      const { links: poses, flange } = linkPoses(q);
      for (let i = 0; i < links.length; ++i) {
        toMatrix4(poses[i], links[i].matrix);
        links[i].matrixWorldNeedsUpdate = true;
      }
      toMatrix4(flange, tool.matrix);
      tool.matrixWorldNeedsUpdate = true;
      return m;
    },
    setSpheres(fk) {
      // fk: {x, y, z, r} arrays
      while (spheres.children.length < fk.x.length) {
        spheres.add(new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12),
          new THREE.MeshBasicMaterial({ color: 0x40e0a0, transparent: true, opacity: 0.25, depthWrite: false })));
      }
      for (let i = 0; i < fk.x.length; ++i) {
        const s = spheres.children[i];
        s.position.set(fk.x[i], fk.y[i], fk.z[i]);
        s.scale.setScalar(fk.r[i]);
      }
    },
  };
}

export { UR5_CHAIN };

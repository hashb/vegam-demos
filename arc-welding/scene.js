// three.js scene of the welding cell: a FANUC M-20iA on a riser with a MIG
// torch, a welding table and the bracket, the weld beads and the arc.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { linkPoses, TORCH, BEND_T, RISER } from './robot.js';
import { TABLE, PARTS, SEAMS } from './cell.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 4.5, 9);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.9;

  const camera = new THREE.PerspectiveCamera(35, 1, 0.02, 60);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.minDistance = 0.25;
  controls.maxDistance = 7;
  controls.maxPolarAngle = Math.PI / 2;
  function setCamera(view) {
    if (view === 'closeup') {
      controls.target.set(1.24, 0, 0.86);
      camera.position.set(0.62, -0.62, 1.32);
    } else {
      controls.target.set(0.72, 0, 0.85);
      camera.position.set(0.4, -3.2, 2.85);
    }
    controls.update();
  }
  setCamera('orbit');

  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(1.2, -0.8, 3.6);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1.8, right: 1.8, top: 1.8, bottom: -1.8, near: 0.5, far: 7 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xe4f0ff, 0.8);
  fill.position.set(2.5, -2, 1.5);
  scene.add(fill);
  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6a6a66, 1.0));

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.MeshStandardMaterial({ roughness: 0.94 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(14, 56, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.33;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  buildCell(scene);
  const robot = await buildRobot(scene);
  const beads = createBeads(scene);
  const arc = createArc(scene);

  // Planned TCP path: welds in the mode's color, the rest muted.
  const pathWeld = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ toneMapped: false }));
  const pathAir = new THREE.LineSegments(new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ toneMapped: false, transparent: true, opacity: 0.55 }));
  for (const m of [pathWeld, pathAir]) { m.frustumCulled = false; scene.add(m); }

  function applyTheme() {
    const style = getComputedStyle(document.body);
    const color = (name) => style.getPropertyValue('--' + name).trim();
    scene.background.set(color('scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(color('floor'));
    grid.material.color.set(color('floor-grid'));
    pathWeld.material.color.set(color('series'));
    pathAir.material.color.set(color('muted'));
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

  return {
    THREE, scene, camera, controls, robot, beads, arc, setCamera, applyTheme,
    // pts: Float32Array of xyz; weld[i]: segment i to i + 1 is on a seam.
    setPath(pts, weld) {
      const a = [], b = [];
      for (let i = 0; i + 1 < pts.length / 3; ++i) {
        const seg = [pts[3 * i], pts[3 * i + 1], pts[3 * i + 2], pts[3 * i + 3], pts[3 * i + 4], pts[3 * i + 5]];
        (weld[i] ? a : b).push(...seg);
      }
      pathWeld.geometry.dispose();
      pathWeld.geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(a, 3));
      pathAir.geometry.dispose();
      pathAir.geometry = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(b, 3));
      applyTheme();
    },
    showPath(v) { pathWeld.visible = pathAir.visible = v; },
    render(time) {
      controls.update();
      arc.update(time);
      renderer.render(scene, camera);
    },
  };
}

function shadowed(m) {
  m.castShadow = m.receiveShadow = true;
  return m;
}

function buildCell(scene) {
  const dark = new THREE.MeshStandardMaterial({ color: 0x2a2e35, metalness: 0.3, roughness: 0.6 });
  const steel = new THREE.MeshStandardMaterial({ color: 0x5b6068, metalness: 0.55, roughness: 0.45 });
  const blank = new THREE.MeshStandardMaterial({ color: 0x8d949c, metalness: 0.7, roughness: 0.38 });
  const add = (geometry, material, position) => {
    const m = shadowed(new THREE.Mesh(geometry, material));
    m.position.set(...position);
    scene.add(m);
    return m;
  };

  // Riser under the robot.
  add(new THREE.BoxGeometry(0.6, 0.6, RISER - 0.01), dark, [0, 0, (RISER - 0.01) / 2]);
  add(new THREE.BoxGeometry(0.66, 0.66, 0.012), steel, [0, 0, RISER - 0.006]);

  // Welding table: a thick top with fixture holes on four legs.
  const [cx, cy] = TABLE.center, [sx, sy] = TABLE.size;
  const top = add(new THREE.BoxGeometry(sx, sy, TABLE.thickness),
    new THREE.MeshStandardMaterial({ color: 0x3d4249, metalness: 0.6, roughness: 0.5, map: holeTexture(sx, sy) }),
    [cx, cy, TABLE.top - TABLE.thickness / 2]);
  top.receiveShadow = true;
  const legH = TABLE.top - TABLE.thickness;
  for (const dx of [-1, 1]) for (const dy of [-1, 1])
    add(new THREE.BoxGeometry(0.07, 0.07, legH), steel, [cx + dx * (sx / 2 - 0.08), cy + dy * (sy / 2 - 0.08), legH / 2]);
  add(new THREE.BoxGeometry(sx - 0.16, 0.05, 0.05), steel, [cx, cy, 0.18]);

  // The bracket.
  for (const p of Object.values(PARTS)) {
    const size = [0, 1, 2].map((k) => p.max[k] - p.min[k]);
    if (!p.triangle) {
      add(new THREE.BoxGeometry(...size), blank, [0, 1, 2].map((k) => (p.min[k] + p.max[k]) / 2));
      continue;
    }
    // Triangle in x (toward the robot) and z, high at the web (+x), extruded along y.
    const shape = new THREE.Shape([new THREE.Vector2(0, 0), new THREE.Vector2(size[0], 0), new THREE.Vector2(size[0], size[2])]);
    const g = new THREE.ExtrudeGeometry(shape, { depth: size[1], bevelEnabled: false });
    g.rotateX(Math.PI / 2);  // shape y -> z, extrusion z -> -y
    const m = add(g, blank, [p.min[0], p.max[1], p.min[2]]);
    m.updateMatrix();
  }
  // Seam lines, faint, where the beads will go.
  const pts = [];
  for (const s of SEAMS) pts.push(...s.from, ...s.to);
  const lines = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)),
    new THREE.LineDashedMaterial({ color: 0xffb020, dashSize: 0.006, gapSize: 0.004, toneMapped: false }));
  lines.computeLineDistances();
  scene.add(lines);
}

function holeTexture(sx, sy) {
  const c = document.createElement('canvas');
  c.width = 64; c.height = 64;
  const g = c.getContext('2d');
  g.fillStyle = '#7d848c';
  g.fillRect(0, 0, 64, 64);
  g.fillStyle = '#2b2f34';
  g.beginPath();
  g.arc(32, 32, 9, 0, 2 * Math.PI);
  g.fill();
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.repeat.set(sx / 0.1, sy / 0.1);
  t.anisotropy = 4;
  return t;
}

async function buildRobot(scene) {
  const loader = new GLTFLoader();
  const names = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'];
  const gltfs = await Promise.all(names.map((n) => loader.loadAsync(`../assets/m20ia/${n}.glb`)));
  const links = gltfs.map((g) => {
    const root = new THREE.Group();
    root.matrixAutoUpdate = false;
    root.add(g.scene);
    g.scene.traverse((o) => { if (o.isMesh) shadowed(o); });
    scene.add(root);
    return root;
  });

  // MIG torch on the flange: mount, body, a bent neck, the nozzle and the wire.
  const torch = new THREE.Group();
  torch.matrixAutoUpdate = false;
  const black = new THREE.MeshStandardMaterial({ color: 0x1d1f23, metalness: 0.2, roughness: 0.55 });
  const chrome = new THREE.MeshStandardMaterial({ color: 0xc9ced6, metalness: 0.9, roughness: 0.25 });
  const copper = new THREE.MeshStandardMaterial({ color: 0xc27a45, metalness: 0.85, roughness: 0.3 });
  const zCyl = (parent, r0, r1, h, z, mat) => {
    const m = shadowed(new THREE.Mesh(new THREE.CylinderGeometry(r1, r0, h, 28), mat));
    m.rotation.x = Math.PI / 2;
    m.position.z = z + h / 2;
    parent.add(m);
    return m;
  };
  zCyl(torch, 0.045, 0.045, 0.04, 0, black);                       // mount
  zCyl(torch, 0.03, 0.03, 0.03, 0.04, chrome);                     // breakaway clutch
  zCyl(torch, TORCH.radius.body, 0.02, TORCH.body - 0.07, 0.07, black);  // body
  const neck = new THREE.Group();
  neck.matrixAutoUpdate = false;
  neck.matrix.set(...BEND_T);
  torch.add(neck);
  const bend = shadowed(new THREE.Mesh(new THREE.SphereGeometry(0.02, 20, 12), black));
  neck.add(bend);
  zCyl(neck, 0.017, 0.014, TORCH.neck - 0.045, 0, chrome);          // gooseneck
  zCyl(neck, 0.015, 0.011, 0.045, TORCH.neck - 0.045, copper);      // nozzle
  zCyl(neck, 0.0006, 0.0006, TORCH.stickout, TORCH.neck, chrome);   // wire
  scene.add(torch);

  return {
    torch,
    setConfiguration(q) {
      const { links: poses, flange } = linkPoses(q);
      for (let i = 0; i < links.length; ++i) {
        links[i].matrix.set(...poses[i]);
        links[i].matrixWorldNeedsUpdate = true;
      }
      torch.matrix.set(...flange);
      torch.matrixWorldNeedsUpdate = true;
    },
  };
}

// ---------------------------------------------------------------------------
// Weld beads: one mesh per arc, an elliptical cross-section swept along the
// seam. Stations: { p: centre, w: across the joint, n: out of the joint,
// a, b: half width and half height, color }. Built when a plan arrives and
// revealed station by station as the torch moves.

const RING = 14;
const SINK = 0.0003;

function createBeads(scene) {
  const material = new THREE.MeshStandardMaterial({ vertexColors: true, metalness: 0.3, roughness: 0.45, side: THREE.DoubleSide });
  let meshes = [];
  return {
    // stations: one array per arc.
    set(arcs) {
      for (const m of meshes) { scene.remove(m); m.geometry.dispose(); }
      meshes = arcs.map((st) => {
        const n = st.length;
        const pos = new Float32Array(n * (RING + 1) * 3), col = new Float32Array(n * (RING + 1) * 3);
        st.forEach((s, i) => {
          // Fillet profile: from the leg end on one face, over the crown, to
          // the leg end on the other, then the root; sunk 0.3 mm into the parts.
          const [n0, n1] = s.legs;
          const at = (k) => {
            if (k === RING) return [0, 1, 2].map((c) => (s.leg / 3) * (n0[c] + n1[c]));
            if (k === RING - 1) return [0, 0, 0];
            const l = k / (RING - 2), bump = 4 * l * (1 - l) * s.crown;
            return [0, 1, 2].map((c) => s.leg * ((1 - l) * n1[c] + l * n0[c]) + bump * s.out[c]);
          };
          for (let k = 0; k <= RING; ++k) {
            const v = at(k), o = (i * (RING + 1) + k) * 3;
            for (let c = 0; c < 3; ++c) pos[o + c] = s.p[c] + v[c] - SINK * (n0[c] + n1[c]);
            col.set(s.color, o);
          }
        });
        const idx = [];
        for (let i = 0; i + 1 < n; ++i)
          for (let k = 0; k < RING; ++k) {
            const a = i * (RING + 1) + k, b = i * (RING + 1) + ((k + 1) % RING);
            const c = a + RING + 1, d = b + RING + 1;
            idx.push(a, b, d, a, d, c);
          }
        // End caps: fans to the centre vertex.
        for (const [i, flip] of [[0, true], [n - 1, false]]) {
          const centre = i * (RING + 1) + RING;
          for (let k = 0; k < RING; ++k) {
            const a = i * (RING + 1) + k, b = i * (RING + 1) + ((k + 1) % RING);
            idx.push(...(flip ? [centre, b, a] : [centre, a, b]));
          }
        }
        const g = new THREE.BufferGeometry();
        g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
        g.setAttribute('color', new THREE.BufferAttribute(col, 3));
        g.setIndex(idx);
        g.computeVertexNormals();
        g.setDrawRange(0, 0);
        const m = shadowed(new THREE.Mesh(g, material));
        m.frustumCulled = false;
        m.userData.stations = n;
        scene.add(m);
        return m;
      });
    },
    // Show the first `count` stations of arc i (all with Infinity).
    reveal(i, count) {
      const m = meshes[i];
      if (!m) return;
      const n = Math.min(count, m.userData.stations);
      m.geometry.setDrawRange(0, n < 2 ? 0 : n >= m.userData.stations ? Infinity : (n - 1) * RING * 6);
    },
    recolor(arcs) {
      arcs.forEach((st, i) => {
        const attr = meshes[i]?.geometry.getAttribute('color');
        if (!attr) return;
        st.forEach((s, j) => { for (let k = 0; k <= RING; ++k) attr.array.set(s.color, (j * (RING + 1) + k) * 3); });
        attr.needsUpdate = true;
      });
    },
    get count() { return meshes.length; },
  };
}

// The arc: a flickering glow and a light at the wire tip.
function createArc(scene) {
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  grad.addColorStop(0, 'rgba(255,255,255,1)');
  grad.addColorStop(0.15, 'rgba(210,235,255,0.95)');
  grad.addColorStop(0.4, 'rgba(120,170,255,0.35)');
  grad.addColorStop(1, 'rgba(80,120,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(c);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
    map: tex, blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false, transparent: true,
  }));
  sprite.scale.setScalar(0.06);
  sprite.renderOrder = 10;
  const light = new THREE.PointLight(0xb8d4ff, 0, 1.6, 1.5);
  scene.add(sprite, light);
  let on = false;
  return {
    set(p, isOn) {
      on = isOn;
      sprite.visible = isOn;
      if (p) { sprite.position.set(...p); light.position.set(...p); }
    },
    update(time) {
      const f = 0.75 + 0.25 * Math.sin(time * 0.061) * Math.sin(time * 0.137 + 1) + 0.15 * Math.random();
      light.intensity = on ? 2.2 * f : 0;
      sprite.scale.setScalar(on ? 0.05 + 0.025 * f : 0.05);
    },
  };
}

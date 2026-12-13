import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { TCP_OFFSET, UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { BOARD, BOARD_N, BOARD_U, BOARD_V } from './cell.js';

const PAPER_PX = 1024;

function uvToPx(u, v) {
  return [
    (0.5 + u * 0.5) * PAPER_PX,
    (0.5 - v * 0.5) * PAPER_PX,
  ];
}

// Map speed ratio r = v / v_target to either realistic black ink weight/opacity
// (thick dark pooling when slow, pale thin streak when fast) or speed heatmap color.
function inkStyle(ratio, heatMap) {
  const clamped = Math.max(0.18, Math.min(2.6, ratio));
  if (heatMap) {
    // Blue/purple = slow (pooling), teal/green = on target, amber/red = too fast (thin)
    let color;
    if (ratio < 0.85) color = '#1f5fbf';
    else if (ratio <= 1.15) color = '#13795b';
    else color = '#d64527';
    const width = Math.max(1.8, Math.min(8.5, 3.2 / Math.pow(clamped, 0.72)));
    return { color, width, alpha: 0.92 };
  }
  const width = Math.max(1.3, Math.min(11.0, 4.6 / Math.pow(clamped, 0.85)));
  const alpha = Math.max(0.28, Math.min(1.0, 0.94 / Math.pow(clamped, 0.72)));
  return { color: '#141922', width, alpha };
}

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.8, 8.5);
  const room = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  pmrem.dispose();
  room.dispose();

  const camera = new THREE.PerspectiveCamera(36, 1, 0.03, 25);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.maxPolarAngle = Math.PI / 2;
  orbit.minDistance = 0.45;
  orbit.maxDistance = 5;

  function setView(boardView = false) {
    if (boardView) {
      orbit.target.set(BOARD.center[0], BOARD.center[1], BOARD.center[2]);
      camera.position.set(
        BOARD.center[0] + BOARD_N[0] * 0.76,
        BOARD.center[1] + BOARD_N[1] * 0.76,
        BOARD.center[2] + BOARD_N[2] * 0.76,
      );
    } else {
      orbit.target.set(0.38, 0.0, 1.03);
      camera.position.set(0.34, -1.44, 1.78);
    }
    orbit.update();
  }
  setView(false);

  scene.add(new THREE.HemisphereLight(0xf3f7ff, 0x7c8188, 1.25));
  const sun = new THREE.DirectionalLight(0xffffff, 2.1);
  sun.position.set(-0.5, -1.1, 3.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.007;
  Object.assign(sun.shadow.camera, { left: -1.4, right: 1.4, top: 1.4, bottom: -1.4, near: 0.5, far: 6 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.7);
  fill.position.set(2.0, 1.2, 2.0);
  scene.add(fill);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshStandardMaterial({ roughness: 0.95 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(12, 48, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.28;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const mat = (color, metalness = 0.12, roughness = 0.48) =>
    new THREE.MeshStandardMaterial({ color, metalness, roughness });
  const steel = mat(0x78828a, 0.70, 0.34);
  const alloy = mat(0xcad0d6, 0.65, 0.34);
  const charcoal = mat(0x28323a, 0.2, 0.52);
  const slate = mat(0x364a59, 0.2, 0.50);
  const maple = mat(0xcbb394, 0.04, 0.68);
  const cobalt = mat(0x1f5fbf, 0.25, 0.35);

  const addMesh = (parent, geo, material, xyz = [0, 0, 0]) => {
    const m = new THREE.Mesh(geo, material);
    m.position.set(...xyz);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  };
  const box = (parent, sizes, material, xyz, corner = 0.004) =>
    addMesh(parent, new RoundedBoxGeometry(...sizes, 2, corner), material, xyz);
  const cyl = (parent, r, h, material, xyz, sides = 36) => {
    const g = new THREE.CylinderGeometry(r, r, h, sides);
    g.rotateX(Math.PI / 2);
    return addMesh(parent, g, material, xyz);
  };

  // Robot pedestal
  cyl(scene, 0.098, 0.904, charcoal, [0, 0, 0.452]);
  cyl(scene, 0.138, 0.018, steel, [0, 0, 0.009]);
  cyl(scene, 0.109, 0.018, steel, [0, 0, 0.9054]);

  // Artist drafting easel stand
  const easelBaseX = BOARD.center[0] + 0.05;
  for (const y of [-0.19, 0.19]) {
    box(scene, [0.045, 0.045, 0.88], slate, [easelBaseX, y, 0.44]);
    box(scene, [0.34, 0.055, 0.022], charcoal, [easelBaseX - 0.02, y, 0.011]);
  }
  box(scene, [0.036, 0.42, 0.036], slate, [easelBaseX, 0, 0.26]);
  box(scene, [0.036, 0.42, 0.036], slate, [easelBaseX, 0, 0.78]);

  // Tilted drafting board group aligned with (BOARD_U, BOARD_V, BOARD_N)
  const boardGroup = new THREE.Group();
  const basis = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(...BOARD_U),
    new THREE.Vector3(...BOARD_V),
    new THREE.Vector3(...BOARD_N),
  );
  basis.setPosition(...BOARD.center);
  boardGroup.matrixAutoUpdate = false;
  boardGroup.matrix.copy(basis);
  scene.add(boardGroup);

  // Maple drafting board slab behind paper (local Z = 0 is the paper surface)
  box(boardGroup, [BOARD.frameW, BOARD.frameH, BOARD.thickness], maple, [0, 0, -BOARD.thickness / 2 - 0.001], 0.006);
  // Subtle lower pen ledge
  box(boardGroup, [BOARD.frameW, 0.014, 0.014], charcoal, [0, -BOARD.frameH / 2 + 0.007, 0.006], 0.003);
  // 4 metallic paper clips near corners
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      box(boardGroup, [0.028, 0.012, 0.005], steel, [sx * (BOARD.width * 0.48), sy * (BOARD.height * 0.495), 0.0025], 0.001);
    }
  }

  // Dynamic paper canvas texture
  const paperCanvas = document.createElement('canvas');
  paperCanvas.width = PAPER_PX;
  paperCanvas.height = PAPER_PX;
  const pctx = paperCanvas.getContext('2d');
  const paperTexture = new THREE.CanvasTexture(paperCanvas);
  paperTexture.colorSpace = THREE.SRGBColorSpace;
  paperTexture.anisotropy = 8;

  const paperMesh = new THREE.Mesh(
    new THREE.PlaneGeometry(BOARD.width, BOARD.height),
    new THREE.MeshStandardMaterial({ map: paperTexture, roughness: 0.88, metalness: 0.0 }),
  );
  paperMesh.position.z = 0.0005;
  paperMesh.receiveShadow = true;
  boardGroup.add(paperMesh);

  function clearPaper() {
    pctx.fillStyle = '#faf8f3';
    pctx.fillRect(0, 0, PAPER_PX, PAPER_PX);
    // Faint drafting border ticks
    pctx.strokeStyle = 'rgba(130, 142, 158, 0.22)';
    pctx.lineWidth = 2;
    pctx.strokeRect(24, 24, PAPER_PX - 48, PAPER_PX - 48);
    paperTexture.needsUpdate = true;
  }
  clearPaper();

  // Load UR5 GLB links
  const loader = new GLTFLoader();
  const assets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));
  const links = assets.map(({ scene: link }) => {
    link.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    link.matrixAutoUpdate = false;
    scene.add(link);
    return link;
  });

  // Spring-loaded artist pen / marker end-effector along tool0 +Z up to TCP_OFFSET
  const pen = new THREE.Group();
  pen.matrixAutoUpdate = false;
  scene.add(pen);
  cyl(pen, 0.034, 0.014, charcoal, [0, 0, 0.007]);
  cyl(pen, 0.022, 0.048, alloy, [0, 0, 0.038]);
  cyl(pen, 0.015, 0.036, steel, [0, 0, 0.080]);
  // Marker barrel
  cyl(pen, 0.011, 0.072, charcoal, [0, 0, 0.134]);
  cyl(pen, 0.0115, 0.012, cobalt, [0, 0, 0.160]);
  // Tapered cone & fine felt tip ending at z = TCP_OFFSET (0.215 m)
  const coneGeo = new THREE.ConeGeometry(0.010, 0.036, 28);
  coneGeo.rotateX(Math.PI / 2);
  addMesh(pen, coneGeo, alloy, [0, 0, 0.188]);
  const nibGeo = new THREE.ConeGeometry(0.0028, 0.011, 18);
  nibGeo.rotateX(Math.PI / 2);
  addMesh(pen, nibGeo, charcoal, [0, 0, TCP_OFFSET - 0.0055]);

  // 3D toolpath line overlays (pen-down strokes + pen-up arches)
  const pathGroup = new THREE.Group();
  scene.add(pathGroup);
  let downLine = null, airLine = null;
  const lineMats = [];

  function setPath(profile, strokeColor) {
    if (downLine) { pathGroup.remove(downLine); downLine.geometry.dispose(); downLine = null; }
    if (airLine) { pathGroup.remove(airLine); airLine.geometry.dispose(); airLine = null; }
    lineMats.length = 0;
    if (!profile) return;

    const downPos = [], airPos = [];
    const { xyz, penDown, t } = profile;
    for (let i = 1; i < t.length; ++i) {
      const a = (i - 1) * 3, b = i * 3;
      const target = penDown[i] && penDown[i - 1] ? downPos : airPos;
      target.push(xyz[a], xyz[a + 1], xyz[a + 2], xyz[b], xyz[b + 1], xyz[b + 2]);
    }
    const res = new THREE.Vector2(canvas.clientWidth || 640, canvas.clientHeight || 480);
    if (downPos.length) {
      const g = new LineSegmentsGeometry().setPositions(downPos);
      const m = new LineMaterial({ color: strokeColor, linewidth: 1.4, transparent: true, opacity: 0.34, resolution: res });
      lineMats.push(m);
      downLine = new LineSegments2(g, m);
      pathGroup.add(downLine);
    }
    if (airPos.length) {
      const g = new LineSegmentsGeometry().setPositions(airPos);
      const m = new LineMaterial({ color: 0x6f839c, linewidth: 1.2, transparent: true, opacity: 0.28, resolution: res });
      lineMats.push(m);
      airLine = new LineSegments2(g, m);
      pathGroup.add(airLine);
    }
  }

  let drawnUntil = 0;
  let activeProfile = null;
  let targetDrawSpeed = 0.18;
  let useHeatMap = false;

  function drawSegment(profile, i) {
    if (!profile.penDown[i] || !profile.penDown[i - 1]) return;
    const u0 = profile.uv[(i - 1) * 2], v0 = profile.uv[(i - 1) * 2 + 1];
    const u1 = profile.uv[i * 2], v1 = profile.uv[i * 2 + 1];
    if (Math.hypot(u1 - u0, v1 - v0) > 0.25) return; // guard stroke jump
    const [x0, y0] = uvToPx(u0, v0);
    const [x1, y1] = uvToPx(u1, v1);
    const sp = 0.5 * (profile.speed[i - 1] + profile.speed[i]);
    const st = inkStyle(sp / targetDrawSpeed, useHeatMap);
    pctx.save();
    pctx.lineCap = 'round';
    pctx.lineJoin = 'round';
    pctx.strokeStyle = st.color;
    pctx.globalAlpha = st.alpha;
    pctx.lineWidth = st.width;
    pctx.beginPath();
    pctx.moveTo(x0, y0);
    pctx.lineTo(x1, y1);
    pctx.stroke();
    pctx.restore();
  }

  function updateInk(idx) {
    if (!activeProfile) return;
    if (idx < drawnUntil) {
      clearPaper();
      drawnUntil = 0;
    }
    if (idx > drawnUntil) {
      const end = Math.min(idx, activeProfile.t.length - 1);
      for (let i = Math.max(1, drawnUntil + 1); i <= end; ++i) drawSegment(activeProfile, i);
      drawnUntil = end;
      paperTexture.needsUpdate = true;
    }
  }

  function setRobotPose(q) {
    const { links: poses, flange } = linkPoses(q);
    for (let i = 0; i < links.length; ++i) links[i].matrix.fromArray(poses[i]).transpose();
    pen.matrix.fromArray(flange).transpose();
  }

  function applyTheme() {
    const s = getComputedStyle(document.body);
    const bg = new THREE.Color(s.getPropertyValue('--scene').trim());
    scene.background.copy(bg);
    scene.fog.color.copy(bg);
    floor.material.color.set(s.getPropertyValue('--floor').trim());
    grid.material.color.set(s.getPropertyValue('--floor-grid').trim());
  }
  applyTheme();
  window.addEventListener('themechange', applyTheme);

  const resize = () => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    for (const m of lineMats) m.resolution.set(w, h);
  };
  new ResizeObserver(resize).observe(canvas);
  resize();

  return {
    setView,
    setShowPath(show) { pathGroup.visible = show; },
    setHeatMap(enabled) {
      if (useHeatMap === enabled) return;
      useHeatMap = enabled;
      const prev = drawnUntil;
      clearPaper();
      drawnUntil = 0;
      if (activeProfile) updateInk(prev);
    },
    loadProfile(profile, drawSpeedMs, strokeColor) {
      activeProfile = profile;
      targetDrawSpeed = drawSpeedMs / 1000;
      drawnUntil = 0;
      clearPaper();
      setPath(profile, strokeColor);
    },
    setFrame(q, sampleIndex) {
      setRobotPose(q);
      updateInk(sampleIndex);
    },
    render() {
      orbit.update();
      renderer.render(scene, camera);
    },
  };
}

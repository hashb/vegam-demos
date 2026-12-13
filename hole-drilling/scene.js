import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { TCP_OFFSET, UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { PANEL, panelPoint } from './cell.js';

const SKIN_PX = 1024;

// Build a thick curved cylindrical fuselage skin mesh (inner face has clean
// UV mapping: u in [0, 1] along yMin..yMax, v in [0, 1] along alphaMin..alphaMax).
function buildCurvedSkinGeometry(segA = 36, segY = 12) {
  const geo = new THREE.BufferGeometry();
  const positions = [], normals = [], uvs = [], indices = [];
  const rIn = PANEL.radius;

  for (let ia = 0; ia <= segA; ++ia) {
    const vf = ia / segA;
    const a = PANEL.alphaMin + vf * (PANEL.alphaMax - PANEL.alphaMin);
    const ca = Math.cos(a), sa = Math.sin(a);
    for (let iy = 0; iy <= segY; ++iy) {
      const uf = iy / segY;
      const y = PANEL.yMin + uf * (PANEL.yMax - PANEL.yMin);
      positions.push(PANEL.xc + rIn * ca, y, PANEL.zc + rIn * sa);
      // Inner face normal points inward toward the robot (-ca, 0, -sa).
      normals.push(-ca, 0, -sa);
      uvs.push(uf, vf);
    }
  }
  const stride = segY + 1;
  for (let ia = 0; ia < segA; ++ia) {
    for (let iy = 0; iy < segY; ++iy) {
      const i0 = ia * stride + iy;
      const i1 = i0 + 1;
      const i2 = i0 + stride;
      const i3 = i2 + 1;
      indices.push(i0, i2, i1, i1, i2, i3);
    }
  }
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

function buildOuterShellGeometry(segA = 36, segY = 8) {
  const geo = new THREE.BufferGeometry();
  const positions = [], normals = [], indices = [];
  const rOut = PANEL.radius + PANEL.thickness;
  for (let ia = 0; ia <= segA; ++ia) {
    const a = PANEL.alphaMin + (ia / segA) * (PANEL.alphaMax - PANEL.alphaMin);
    const ca = Math.cos(a), sa = Math.sin(a);
    for (let iy = 0; iy <= segY; ++iy) {
      const y = PANEL.yMin + (iy / segY) * (PANEL.yMax - PANEL.yMin);
      positions.push(PANEL.xc + rOut * ca, y, PANEL.zc + rOut * sa);
      normals.push(ca, 0, sa);
    }
  }
  const stride = segY + 1;
  for (let ia = 0; ia < segA; ++ia) {
    for (let iy = 0; iy < segY; ++iy) {
      const i0 = ia * stride + iy;
      const i1 = i0 + 1;
      const i2 = i0 + stride;
      const i3 = i2 + 1;
      indices.push(i0, i1, i2, i1, i3, i2);
    }
  }
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geo.setIndex(indices);
  return geo;
}

function holeToUvPx(hole) {
  const u = (hole.y - PANEL.yMin) / (PANEL.yMax - PANEL.yMin);
  const v = (hole.alpha - PANEL.alphaMin) / (PANEL.alphaMax - PANEL.alphaMin);
  return [u * SKIN_PX, (1 - v) * SKIN_PX];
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
  orbit.minDistance = 0.48;
  orbit.maxDistance = 5;

  function setView(closeup = false) {
    if (closeup) {
      orbit.target.set(0.60, 0.0, 1.08);
      camera.position.set(0.02, -0.80, 1.18);
    } else {
      orbit.target.set(0.42, 0.0, 1.08);
      camera.position.set(-0.56, -1.48, 1.50);
    }
    orbit.update();
  }
  setView(false);

  scene.add(new THREE.HemisphereLight(0xf2f6ff, 0x7c8288, 1.25));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(-0.6, -1.1, 3.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.007;
  Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 6 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.75);
  fill.position.set(1.8, 1.4, 2.0);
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

  const mat = (color, metalness = 0.14, roughness = 0.46) =>
    new THREE.MeshStandardMaterial({ color, metalness, roughness });
  const steel = mat(0x747f88, 0.72, 0.34);
  const alloy = mat(0xcad2d9, 0.74, 0.28);
  const primer = mat(0x5f7b58, 0.22, 0.58); // aerospace zinc-chromate primer accent
  const charcoal = mat(0x28323b, 0.22, 0.50);
  const jigBlue = mat(0x335266, 0.28, 0.45);
  const cobalt = mat(0x1f5fbf, 0.25, 0.36);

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

  // Aerospace fuselage jig frame behind the curved skin
  const jigX = PANEL.xc + PANEL.radius + PANEL.thickness + 0.065;
  for (const y of [PANEL.yMin - 0.03, PANEL.yMax + 0.03]) {
    box(scene, [0.06, 0.055, 1.30], jigBlue, [jigX, y, 0.65]);
    box(scene, [0.22, 0.11, 0.02], steel, [jigX - 0.02, y, 0.01]);
    // Upper and lower clamping arms reaching forward to hold the curved skin edges
    for (const alpha of [PANEL.alphaMin, PANEL.alphaMax]) {
      const pEdge = panelPoint(alpha, y, PANEL.thickness + 0.012);
      const dx = jigX - pEdge[0];
      box(scene, [Math.max(0.06, dx), 0.036, 0.032], steel, [pEdge[0] + dx * 0.5, y, pEdge[2]], 0.003);
    }
  }
  box(scene, [0.05, PANEL.yMax - PANEL.yMin + 0.10, 0.05], jigBlue, [jigX, 0, 0.32]);
  box(scene, [0.05, PANEL.yMax - PANEL.yMin + 0.10, 0.05], jigBlue, [jigX, 0, 1.26]);

  // Dynamic curved aircraft skin canvas texture
  const skinCanvas = document.createElement('canvas');
  skinCanvas.width = SKIN_PX;
  skinCanvas.height = SKIN_PX;
  const sctx = skinCanvas.getContext('2d');
  const skinTex = new THREE.CanvasTexture(skinCanvas);
  skinTex.colorSpace = THREE.SRGBColorSpace;
  skinTex.anisotropy = 8;

  const innerSkin = new THREE.Mesh(
    buildCurvedSkinGeometry(),
    new THREE.MeshStandardMaterial({ map: skinTex, metalness: 0.52, roughness: 0.36, side: THREE.DoubleSide }),
  );
  innerSkin.castShadow = innerSkin.receiveShadow = true;
  scene.add(innerSkin);

  const outerSkin = new THREE.Mesh(buildOuterShellGeometry(), primer);
  outerSkin.castShadow = outerSkin.receiveShadow = true;
  scene.add(outerSkin);

  // Curved structural fuselage ribs along the outer back of the skin
  for (const y of [PANEL.yMin + 0.02, 0, PANEL.yMax - 0.02]) {
    const pts = [];
    for (let i = 0; i <= 18; ++i) {
      const a = PANEL.alphaMin + (i / 18) * (PANEL.alphaMax - PANEL.alphaMin);
      const p = panelPoint(a, y, PANEL.thickness + 0.016);
      pts.push(new THREE.Vector3(...p));
    }
    const rib = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 20, 0.012, 8, false), alloy);
    rib.castShadow = rib.receiveShadow = true;
    scene.add(rib);
  }

  let currentHoles = [];
  let lastDrilledCount = -1;

  function redrawSkin(drilledCount) {
    if (drilledCount === lastDrilledCount) return;
    lastDrilledCount = drilledCount;

    // Brushed aircraft aluminum base
    const grad = sctx.createLinearGradient(0, 0, 0, SKIN_PX);
    grad.addColorStop(0, '#cfd6de');
    grad.addColorStop(0.5, '#dde3ea');
    grad.addColorStop(1, '#c4ccd5');
    sctx.fillStyle = grad;
    sctx.fillRect(0, 0, SKIN_PX, SKIN_PX);

    // Subtle horizontal fuselage lap-seam / stringer guide lines
    sctx.strokeStyle = 'rgba(72, 86, 102, 0.14)';
    sctx.lineWidth = 2;
    for (let k = 1; k < 4; ++k) {
      const y = (k / 4) * SKIN_PX;
      sctx.beginPath();
      sctx.moveTo(0, y);
      sctx.lineTo(SKIN_PX, y);
      sctx.stroke();
    }

    // Aerospace stencil border
    sctx.strokeStyle = 'rgba(42, 68, 52, 0.35)';
    sctx.lineWidth = 6;
    sctx.strokeRect(18, 18, SKIN_PX - 36, SKIN_PX - 36);

    // Draw target crosshairs for undrilled holes and crisp countersunk holes for drilled ones
    for (let i = 0; i < currentHoles.length; ++i) {
      const [px, py] = holeToUvPx(currentHoles[i]);
      if (i < drilledCount) {
        // Bright machined countersink chamfer ring
        sctx.beginPath();
        sctx.arc(px, py, 14, 0, Math.PI * 2);
        sctx.fillStyle = '#eef3f7';
        sctx.fill();
        sctx.lineWidth = 2;
        sctx.strokeStyle = '#6d7a88';
        sctx.stroke();
        // Dark drilled bore
        sctx.beginPath();
        sctx.arc(px, py, 9.5, 0, Math.PI * 2);
        sctx.fillStyle = '#181e26';
        sctx.fill();
      } else {
        // Faint layout crosshair target
        sctx.strokeStyle = 'rgba(31, 95, 191, 0.45)';
        sctx.lineWidth = 2;
        sctx.beginPath();
        sctx.moveTo(px - 10, py); sctx.lineTo(px + 10, py);
        sctx.moveTo(px, py - 10); sctx.lineTo(px, py + 10);
        sctx.stroke();
        sctx.beginPath();
        sctx.arc(px, py, 5, 0, Math.PI * 2);
        sctx.stroke();
      }
    }
    skinTex.needsUpdate = true;
  }

  // Load UR5 links
  const loader = new GLTFLoader();
  const assets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));
  const links = assets.map(({ scene: link }) => {
    link.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    link.matrixAutoUpdate = false;
    scene.add(link);
    return link;
  });

  // Aerospace pneumatic drill end-effector along tool0 +Z up to TCP_OFFSET (0.215 m)
  const drill = new THREE.Group();
  drill.matrixAutoUpdate = false;
  scene.add(drill);
  cyl(drill, 0.038, 0.016, charcoal, [0, 0, 0.008]);
  cyl(drill, 0.032, 0.076, jigBlue, [0, 0, 0.054]);
  cyl(drill, 0.034, 0.012, cobalt, [0, 0, 0.042]);
  cyl(drill, 0.026, 0.034, alloy, [0, 0, 0.109]);
  // Pressure-foot / bushing guide collar
  cyl(drill, 0.018, 0.026, steel, [0, 0, 0.139]);

  // Spinning chuck + spiral fluted twist drill bit
  const rotor = new THREE.Group();
  drill.add(rotor);
  cyl(rotor, 0.015, 0.020, charcoal, [0, 0, 0.160], 6);
  const bitLen = TCP_OFFSET - 0.170;
  cyl(rotor, 0.0042, bitLen, steel, [0, 0, 0.170 + bitLen / 2], 16);
  for (const phase of [0, Math.PI]) {
    const pts = Array.from({ length: 22 }, (_, i) => {
      const f = i / 21;
      return new THREE.Vector3(
        0.0044 * Math.cos(phase + 6.5 * f),
        0.0044 * Math.sin(phase + 6.5 * f),
        0.172 + f * (bitLen - 0.004),
      );
    });
    addMesh(rotor, new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 22, 0.0009, 4), charcoal);
  }

  // Subtle metallic chip spray at the drill tip when engaged
  const chipCount = 20;
  const chipPos = new Float32Array(chipCount * 3);
  const chipGeo = new THREE.BufferGeometry();
  chipGeo.setAttribute('position', new THREE.BufferAttribute(chipPos, 3));
  const chips = new THREE.Points(chipGeo, new THREE.PointsMaterial({ color: 0xe6eef6, size: 0.006, transparent: true, opacity: 0.85 }));
  chips.visible = false;
  scene.add(chips);

  // 3D toolpath overlay (air hops + shaded plunge zones)
  const pathGroup = new THREE.Group();
  scene.add(pathGroup);
  let airLine = null, plungeLine = null;
  const lineMats = [];

  function setPath(profile, modeColor) {
    if (airLine) { pathGroup.remove(airLine); airLine.geometry.dispose(); airLine = null; }
    if (plungeLine) { pathGroup.remove(plungeLine); plungeLine.geometry.dispose(); plungeLine = null; }
    lineMats.length = 0;
    if (!profile) return;

    const airPos = [], plungePos = [];
    const { xyz, engagement, t } = profile;
    for (let i = 1; i < t.length; ++i) {
      const a = (i - 1) * 3, b = i * 3;
      const inPlunge = engagement[i] > 0.15 || engagement[i - 1] > 0.15;
      const dst = inPlunge ? plungePos : airPos;
      dst.push(xyz[a], xyz[a + 1], xyz[a + 2], xyz[b], xyz[b + 1], xyz[b + 2]);
    }
    const res = new THREE.Vector2(canvas.clientWidth || 640, canvas.clientHeight || 480);
    if (airPos.length) {
      const m = new LineMaterial({ color: modeColor, linewidth: 1.5, transparent: true, opacity: 0.42, resolution: res });
      lineMats.push(m);
      airLine = new LineSegments2(new LineSegmentsGeometry().setPositions(airPos), m);
      pathGroup.add(airLine);
    }
    if (plungePos.length) {
      const m = new LineMaterial({ color: 0xd96b1f, linewidth: 3.6, transparent: true, opacity: 0.95, resolution: res });
      lineMats.push(m);
      plungeLine = new LineSegments2(new LineSegmentsGeometry().setPositions(plungePos), m);
      pathGroup.add(plungeLine);
    }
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

  let spinAngle = 0;

  return {
    setView,
    setShowPath(show) { pathGroup.visible = show; },
    loadPlan(holes, profile, modeColor) {
      currentHoles = holes;
      lastDrilledCount = -1;
      redrawSkin(0);
      setPath(profile, modeColor);
    },
    setFrame(q, drilledCount, engaged, tcpXyz, t) {
      const { links: poses, flange } = linkPoses(q);
      for (let i = 0; i < links.length; ++i) links[i].matrix.fromArray(poses[i]).transpose();
      drill.matrix.fromArray(flange).transpose();
      spinAngle += engaged ? 0.55 : 0.12;
      rotor.rotation.z = spinAngle;
      redrawSkin(drilledCount);

      chips.visible = engaged;
      if (engaged && tcpXyz) {
        for (let i = 0; i < chipCount; ++i) {
          const ph = ((t * 5.2 + i * 0.37) % 1);
          const ang = i * 2.39996 + t * 4;
          const r = 0.005 + 0.032 * ph;
          chipPos[i * 3] = tcpXyz[0] - 0.025 * ph;
          chipPos[i * 3 + 1] = tcpXyz[1] + r * Math.cos(ang);
          chipPos[i * 3 + 2] = tcpXyz[2] + r * Math.sin(ang) - 0.022 * ph * ph;
        }
        chipGeo.attributes.position.needsUpdate = true;
      }
    },
    render() {
      orbit.update();
      renderer.render(scene, camera);
    },
  };
}

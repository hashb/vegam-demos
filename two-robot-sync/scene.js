import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { TCP_OFFSET, UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { ARM_A_BASE, ARM_B_BASE, PANEL, SYNC_POSES } from './cell.js';

function applyShiftedPose(obj, matArr, offset) {
  obj.matrix.fromArray(matArr).transpose();
  obj.matrix.elements[12] += offset[0];
  obj.matrix.elements[13] += offset[1];
  obj.matrix.elements[14] += offset[2];
}

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 4.5, 10.5);
  const room = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  pmrem.dispose();
  room.dispose();

  const camera = new THREE.PerspectiveCamera(37, 1, 0.03, 30);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.maxPolarAngle = Math.PI / 2;
  orbit.minDistance = 0.65;
  orbit.maxDistance = 6.5;

  function setView(top = false) {
    orbit.target.set(0.32, 0.0, 0.96);
    if (top) camera.position.set(0.36, -0.01, 2.95);
    else camera.position.set(2.05, -1.55, 1.72);
    orbit.update();
  }
  setView(false);

  scene.add(new THREE.HemisphereLight(0xf3f7ff, 0x7c828a, 1.25));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(0.4, -1.2, 3.6);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.007;
  Object.assign(sun.shadow.camera, { left: -1.8, right: 1.8, top: 1.8, bottom: -1.8, near: 0.5, far: 7 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.72);
  fill.position.set(-1.5, 1.6, 2.2);
  scene.add(fill);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.MeshStandardMaterial({ roughness: 0.95 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(14, 56, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.28;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const mat = (color, metalness = 0.14, roughness = 0.46) =>
    new THREE.MeshStandardMaterial({ color, metalness, roughness });
  const steel = mat(0x76808a, 0.72, 0.34);
  const alloy = mat(0xcad2da, 0.70, 0.30);
  const charcoal = mat(0x27323b, 0.22, 0.50);
  const frameBlue = mat(0x335266, 0.25, 0.48);
  const armAColor = mat(0x1f5fbf, 0.24, 0.36);
  const armBColor = mat(0x167e79, 0.24, 0.36);
  const carbonMat = new THREE.MeshStandardMaterial({ color: 0x2a333e, metalness: 0.42, roughness: 0.32 });
  const carbonWarnMat = new THREE.MeshStandardMaterial({ color: 0x9b2d2d, metalness: 0.28, roughness: 0.40, transparent: true, opacity: 0.72 });
  const strainMat = new THREE.MeshStandardMaterial({ color: 0xe03b3b, emissive: 0x8f1515, roughness: 0.35 });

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

  // Two UR5 pedestals at ARM_A_BASE and ARM_B_BASE
  for (const [base, collarMat] of [[ARM_A_BASE, armAColor], [ARM_B_BASE, armBColor]]) {
    const [bx, by] = base;
    cyl(scene, 0.098, 0.904, charcoal, [bx, by, 0.452]);
    cyl(scene, 0.142, 0.018, steel, [bx, by, 0.009]);
    cyl(scene, 0.112, 0.018, steel, [bx, by, 0.9054]);
    cyl(scene, 0.104, 0.022, collarMat, [bx, by, 0.87]);
  }
  // Tie beam connecting the two pedestals cleanly along the floor
  box(scene, [0.16, 1.12, 0.024], charcoal, [0, 0, 0.012], 0.003);

  // Pick rack (left-biased) and Assembly cradle (right-biased)
  const makeCradle = (cx, cy, accentMat) => {
    for (const dy of [-0.34, 0.34]) {
      box(scene, [0.05, 0.05, 0.84], frameBlue, [cx, cy + dy, 0.42]);
      box(scene, [0.14, 0.10, 0.016], steel, [cx, cy + dy, 0.008]);
      box(scene, [0.24, 0.04, 0.022], alloy, [cx, cy + dy, 0.85]);
      box(scene, [0.22, 0.032, 0.008], accentMat, [cx, cy + dy, 0.864], 0.002);
    }
    box(scene, [0.04, 0.68, 0.04], frameBlue, [cx, cy, 0.28]);
  };
  makeCradle(SYNC_POSES[0].p[0], SYNC_POSES[0].p[1], armAColor);
  makeCradle(SYNC_POSES.at(-1).p[0], SYNC_POSES.at(-1).p[1], armBColor);

  // Center fixture barrier between the two stations (explains the lift-and-bank arc!)
  box(scene, [0.06, 0.06, 0.96], charcoal, [0.54, 0.0, 0.48]);
  box(scene, [0.14, 0.14, 0.018], steel, [0.54, 0.0, 0.009]);
  box(scene, [0.08, 0.09, 0.05], mat(0xd4820a, 0.2, 0.45), [0.54, 0.0, 0.985], 0.005);

  // Load UR5 GLB links once and clone for Arm A and Arm B
  const loader = new GLTFLoader();
  const baseAssets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));

  function buildRobot(accentMat) {
    const links = baseAssets.map(({ scene: src }) => {
      const clone = src.clone(true);
      clone.traverse((o) => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
      clone.matrixAutoUpdate = false;
      scene.add(clone);
      return clone;
    });

    // Dual-pad vacuum gripper along tool0 +Z ending at TCP_OFFSET (0.215 m)
    const gripper = new THREE.Group();
    gripper.matrixAutoUpdate = false;
    scene.add(gripper);
    cyl(gripper, 0.036, 0.014, charcoal, [0, 0, 0.007]);
    cyl(gripper, 0.030, 0.020, accentMat, [0, 0, 0.024]);
    cyl(gripper, 0.018, 0.120, steel, [0, 0, 0.094]);
    box(gripper, [0.135, 0.034, 0.022], alloy, [0, 0, 0.165], 0.004);
    for (const dx of [-0.048, 0.048]) {
      cyl(gripper, 0.010, 0.026, steel, [dx, 0, 0.188]);
      cyl(gripper, 0.022, 0.012, charcoal, [dx, 0, TCP_OFFSET - 0.006]);
    }
    return { links, gripper };
  }

  const robotA = buildRobot(armAColor);
  const robotB = buildRobot(armBColor);

  // Shared composite panel (intact rigid view)
  const rigidPanel = new THREE.Group();
  scene.add(rigidPanel);
  box(rigidPanel, [PANEL.width, PANEL.length, PANEL.thickness], carbonMat, [0, 0, -PANEL.thickness / 2], 0.004);
  for (const dx of [-PANEL.width * 0.44, PANEL.width * 0.44]) {
    box(rigidPanel, [0.016, PANEL.length - 0.02, PANEL.thickness + 0.004], alloy, [dx, 0, -PANEL.thickness / 2], 0.002);
  }
  for (const dy of [-PANEL.gripSpan * 0.5, PANEL.gripSpan * 0.5]) {
    box(rigidPanel, [0.16, 0.06, 0.004], steel, [0, dy, 0.002], 0.001);
  }

  // Torn/strained split halves + red strain connector bar (visible when spanErr > 8 mm!)
  const makeHalf = () => {
    const g = new THREE.Group();
    box(g, [PANEL.width, PANEL.length * 0.48, PANEL.thickness], carbonWarnMat, [0, 0, -PANEL.thickness / 2], 0.004);
    scene.add(g);
    g.visible = false;
    return g;
  };
  const halfA = makeHalf();
  const halfB = makeHalf();
  const strainBar = new THREE.Mesh(new THREE.CylinderGeometry(0.010, 0.010, 1, 16), strainMat);
  strainBar.visible = false;
  scene.add(strainBar);

  // 3D paths & sync waypoint markers
  const pathGroup = new THREE.Group();
  scene.add(pathGroup);
  let lineA = null, lineB = null;
  const lineMats = [];
  const syncMarkers = [];

  function setPaths(plan, profile) {
    for (const l of [lineA, lineB]) {
      if (l) { pathGroup.remove(l); l.geometry.dispose(); }
    }
    for (const m of syncMarkers) pathGroup.remove(m);
    syncMarkers.length = 0;
    lineMats.length = 0;
    lineA = lineB = null;
    if (!profile) return;

    const posA = [], posB = [];
    for (let i = 1; i < profile.t.length; ++i) {
      const a = (i - 1) * 3, b = i * 3;
      posA.push(profile.tcpA[a], profile.tcpA[a + 1], profile.tcpA[a + 2], profile.tcpA[b], profile.tcpA[b + 1], profile.tcpA[b + 2]);
      posB.push(profile.tcpB[a], profile.tcpB[a + 1], profile.tcpB[a + 2], profile.tcpB[b], profile.tcpB[b + 1], profile.tcpB[b + 2]);
    }
    const res = new THREE.Vector2(canvas.clientWidth || 640, canvas.clientHeight || 480);
    const mA = new LineMaterial({ color: 0x1f5fbf, linewidth: 2.0, transparent: true, opacity: 0.70, resolution: res });
    const mB = new LineMaterial({ color: 0x167e79, linewidth: 2.0, transparent: true, opacity: 0.70, resolution: res });
    lineMats.push(mA, mB);
    lineA = new LineSegments2(new LineSegmentsGeometry().setPositions(posA), mA);
    lineB = new LineSegments2(new LineSegmentsGeometry().setPositions(posB), mB);
    pathGroup.add(lineA, lineB);

    const sphereGeo = new THREE.OctahedronGeometry(0.012, 0);
    for (const pt of plan.syncPointsA) {
      const mk = new THREE.Mesh(sphereGeo, armAColor);
      mk.position.set(...pt);
      pathGroup.add(mk);
      syncMarkers.push(mk);
    }
    for (const pt of plan.syncPointsB) {
      const mk = new THREE.Mesh(sphereGeo, armBColor);
      mk.position.set(...pt);
      pathGroup.add(mk);
      syncMarkers.push(mk);
    }
  }

  const vA = new THREE.Vector3(), vB = new THREE.Vector3(), mid = new THREE.Vector3();
  const yAxis = new THREE.Vector3(), zAxis = new THREE.Vector3(), xAxis = new THREE.Vector3();
  const zA = new THREE.Vector3(), zB = new THREE.Vector3();
  const basisMat = new THREE.Matrix4();

  function updatePanel(posesA, posesB, spanErrMm) {
    const ta = posesA.tcp, tb = posesB.tcp;
    vA.set(ta[3] + ARM_A_BASE[0], ta[7] + ARM_A_BASE[1], ta[11] + ARM_A_BASE[2]);
    vB.set(tb[3] + ARM_B_BASE[0], tb[7] + ARM_B_BASE[1], tb[11] + ARM_B_BASE[2]);
    // Outward panel normal is -approach = -toolZ
    zA.set(-ta[2], -ta[6], -ta[10]).normalize();
    zB.set(-tb[2], -tb[6], -tb[10]).normalize();

    yAxis.subVectors(vB, vA);
    const dist = yAxis.length();
    if (dist > 1e-4) yAxis.divideScalar(dist);
    else yAxis.set(0, 1, 0);
    zAxis.addVectors(zA, zB).normalize();
    xAxis.crossVectors(yAxis, zAxis).normalize();
    zAxis.crossVectors(xAxis, yAxis).normalize();
    mid.addVectors(vA, vB).multiplyScalar(0.5);

    const torn = spanErrMm > 8;
    rigidPanel.visible = !torn;
    halfA.visible = torn;
    halfB.visible = torn;
    strainBar.visible = torn;

    basisMat.makeBasis(xAxis, yAxis, zAxis);
    if (!torn) {
      rigidPanel.position.copy(mid);
      rigidPanel.quaternion.setFromRotationMatrix(basisMat);
    } else {
      // Anchor each half to its respective gripper so the tear/gap is unmistakable!
      const halfOffset = PANEL.gripSpan * 0.25;
      halfA.position.copy(vA).addScaledVector(yAxis, halfOffset);
      halfA.quaternion.setFromRotationMatrix(basisMat);
      halfB.position.copy(vB).addScaledVector(yAxis, -halfOffset);
      halfB.quaternion.setFromRotationMatrix(basisMat);

      strainBar.position.copy(mid);
      strainBar.scale.set(1, dist, 1);
      strainBar.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), yAxis);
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

  return {
    setView,
    setShowPath(show) { pathGroup.visible = show; },
    loadProfile(plan, profile) {
      setPaths(plan, profile);
    },
    setFrame(qA, qB, spanErrMm) {
      const pA = linkPoses(qA);
      const pB = linkPoses(qB);
      for (let i = 0; i < robotA.links.length; ++i) {
        applyShiftedPose(robotA.links[i], pA.links[i], ARM_A_BASE);
        applyShiftedPose(robotB.links[i], pB.links[i], ARM_B_BASE);
      }
      applyShiftedPose(robotA.gripper, pA.flange, ARM_A_BASE);
      applyShiftedPose(robotB.gripper, pB.flange, ARM_B_BASE);
      updatePanel(pA, pB, spanErrMm);
    },
    render() {
      orbit.update();
      renderer.render(scene, camera);
    },
  };
}

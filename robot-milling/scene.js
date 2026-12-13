import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { FIXTURE_TOP, MAX_FEED, STOCK, TOOL_OFFSET, TOOL_RADIUS } from './cell.js';

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 3.6, 8);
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
  orbit.minDistance = 0.52;
  orbit.maxDistance = 5;
  function setView(top = false) {
    orbit.target.set(0.50, 0, 0.84);
    if (top) camera.position.set(0.52, -0.002, 2.38);
    else camera.position.set(1.76, -1.56, 1.56);
    orbit.update();
  }
  setView();

  scene.add(new THREE.HemisphereLight(0xf0f6ff, 0x7d807c, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(-0.4, -0.9, 3.3);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.007;
  Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 6 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.7);
  fill.position.set(2, 1, 2);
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

  const material = (color, metalness = 0.12, roughness = 0.49) => new THREE.MeshStandardMaterial({ color, metalness, roughness });
  const steel = material(0x747e85, 0.68, 0.37), alloy = material(0xc8ced4, 0.68, 0.34);
  const enamel = material(0x335261), black = material(0x27343c), jaw = material(0x455461, 0.6);
  const mesh = (parent, geometry, mat, xyz) => {
    const object = new THREE.Mesh(geometry, mat);
    object.position.set(...xyz);
    object.castShadow = object.receiveShadow = true;
    parent.add(object);
    return object;
  };
  const box = (parent, sizes, mat, xyz, corner = 0.004) => mesh(parent, new RoundedBoxGeometry(...sizes, 2, corner), mat, xyz);
  const cylinder = (parent, radius, height, mat, xyz, sides = 40) => {
    const geo = new THREE.CylinderGeometry(radius, radius, height, sides);
    geo.rotateX(Math.PI / 2);
    return mesh(parent, geo, mat, xyz);
  };

  // Pedestal and milling fixture table
  cylinder(scene, 0.098, 0.904, black, [0, 0, 0.452]);
  cylinder(scene, 0.138, 0.018, steel, [0, 0, 0.009]);
  cylinder(scene, 0.109, 0.018, steel, [0, 0, 0.9054]);
  const centre = (STOCK.x0 + STOCK.x1) / 2;
  for (const x of [centre - 0.25, centre + 0.25]) {
    for (const y of [-0.296, 0.296]) {
      box(scene, [0.064, 0.064, 0.71], enamel, [x, y, 0.376]);
      box(scene, [0.095, 0.095, 0.017], steel, [x, y, 0.013]);
    }
    box(scene, [0.042, 0.60, 0.045], enamel, [x, 0, 0.22]);
  }
  box(scene, [0.57, 0.66, 0.081], enamel, [centre, 0, 0.723]);
  box(scene, [0.58, 0.67, 0.026], jaw, [centre, 0, FIXTURE_TOP - 0.013]);
  for (const y of [-0.285, -0.263, 0.263, 0.285]) {
    box(scene, [0.566, 0.007, 0.001], black, [centre, y, FIXTURE_TOP + 0.00055], 0.0002);
  }
  box(scene, [STOCK.x1 - STOCK.x0, STOCK.y1 - STOCK.y0, STOCK.height], alloy,
    [centre, 0, STOCK.top - STOCK.height / 2], 0.002);
  for (const x of [STOCK.x0 - 0.024, STOCK.x1 + 0.024]) {
    for (const y of [-0.166, 0.166]) {
      box(scene, [0.044, 0.052, 0.033], steel, [x, y, FIXTURE_TOP + 0.0165]);
      const inward = x < centre ? 1 : -1;
      box(scene, [0.037, 0.033, 0.014], jaw, [x + 0.013 * inward, y, FIXTURE_TOP + 0.038]);
      cylinder(scene, 0.011, 0.015, alloy, [x, y, FIXTURE_TOP + 0.052], 6);
    }
  }

  const loader = new GLTFLoader();
  const assets = await Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`)));
  const links = assets.map(({ scene: link }) => {
    link.traverse(o => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    link.matrixAutoUpdate = false;
    scene.add(link);
    return link;
  });

  // High-speed spindle with independently spinning collet & helical endmill
  const spindle = new THREE.Group();
  spindle.matrixAutoUpdate = false;
  scene.add(spindle);
  cylinder(spindle, 0.038, 0.016, jaw, [0, 0, 0.008]);
  cylinder(spindle, 0.034, 0.094, black, [0, 0, 0.061]);
  cylinder(spindle, 0.031, 0.040, steel, [0, 0, 0.117]);
  for (let i = 0; i < 8; ++i) cylinder(spindle, 0.0355, 0.002, steel, [0, 0, 0.027 + 0.008 * i]);
  cylinder(spindle, 0.022, 0.018, jaw, [0, 0, 0.144]);

  const rotor = new THREE.Group();
  spindle.add(rotor);
  cylinder(rotor, 0.015, 0.020, alloy, [0, 0, 0.163], 6);
  cylinder(rotor, TOOL_RADIUS, TOOL_OFFSET - 0.170, steel, [0, 0, (TOOL_OFFSET + 0.170) / 2]);
  for (const angle of [0, Math.PI]) {
    const vertices = Array.from({ length: 26 }, (_, i) => {
      const t = i / 25;
      return new THREE.Vector3(
        TOOL_RADIUS * Math.cos(angle + 4.2 * t),
        TOOL_RADIUS * Math.sin(angle + 4.2 * t),
        0.176 + t * (TOOL_OFFSET - 0.176),
      );
    });
    mesh(rotor, new THREE.TubeGeometry(new THREE.CatmullRomCurve3(vertices), 26, 0.0012, 5), black, [0, 0, 0]);
  }

  // Subtle aluminum chip spray at cutter contact while cutting
  const chipCount = 24;
  const chipPos = new Float32Array(chipCount * 3);
  const chipSeeds = Array.from({ length: chipCount }, (_, i) => ({
    angle: i * 2.39996,
    speed: 0.025 + 0.04 * ((i * 7) % 11) / 11,
    lift: 0.018 + 0.03 * ((i * 5) % 9) / 9,
    phase: i / chipCount,
  }));
  const chipGeo = new THREE.BufferGeometry();
  chipGeo.setAttribute('position', new THREE.BufferAttribute(chipPos, 3));
  const chips = new THREE.Points(chipGeo, new THREE.PointsMaterial({
    color: 0xe6edf4, size: 0.005, transparent: true, opacity: 0.85, depthWrite: false,
  }));
  chips.visible = false;
  chips.frustumCulled = false;
  scene.add(chips);

  // Feed-colored toolpath line, progressive milled grooves, and predicted error map
  const feedLine = new LineSegments2(new LineSegmentsGeometry(), new LineMaterial({ color: 0xffffff, vertexColors: true, linewidth: 2.6, toneMapped: false }));
  feedLine.visible = false;
  scene.add(feedLine);

  const milledGroove = new THREE.Mesh(
    new THREE.BufferGeometry(),
    new THREE.MeshStandardMaterial({ color: 0x627382, metalness: 0.82, roughness: 0.24, side: THREE.DoubleSide }),
  );
  milledGroove.receiveShadow = true;
  milledGroove.frustumCulled = false;
  scene.add(milledGroove);

  const errorMap = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, toneMapped: false }));
  errorMap.frustumCulled = false;
  scene.add(errorMap);

  // Translucent shaded + wireframe compliance ellipsoid for unmistakable visibility
  const ellipsoidGroup = new THREE.Group();
  ellipsoidGroup.matrixAutoUpdate = false;
  ellipsoidGroup.frustumCulled = false;
  ellipsoidGroup.visible = false;
  const sphereGeo = new THREE.SphereGeometry(1, 24, 16);
  const ellipsoidFill = new THREE.Mesh(sphereGeo, new THREE.MeshStandardMaterial({
    color: 0x2a76e0, roughness: 0.35, metalness: 0.1, transparent: true, opacity: 0.24, depthWrite: false,
  }));
  const ellipsoidWire = new THREE.Mesh(sphereGeo, new THREE.MeshBasicMaterial({
    color: 0x1f5fbf, wireframe: true, transparent: true, opacity: 0.55, depthWrite: false,
  }));
  ellipsoidGroup.add(ellipsoidFill, ellipsoidWire);
  scene.add(ellipsoidGroup);

  const low = new THREE.Color(0x2562c0), high = new THREE.Color(0x3ec28d);
  const onTarget = new THREE.Color(0x1f8e88), above = new THREE.Color(0xd94832);
  const color = new THREE.Color();
  let grooveTimes = [];

  function setProfile(move, tolerance) {
    const positions = [], feedColors = [], surface = [], groove = [], errorColors = [];
    grooveTimes = [];
    const dt = move.t[1] - move.t[0];
    for (const [start, end] of move.passes) {
      const index = Array.from({ length: 91 }, (_, i) => Math.min(move.t.length - 1, Math.round((start + i * (end - start) / 90) / dt)));
      for (let k = 1; k < index.length; ++k) {
        const a = index[k - 1], b = index[k];
        if (a === b) continue;
        for (const i of [a, b]) {
          const x = move.xyz[3 * i], y = move.xyz[3 * i + 1];
          positions.push(x, y, STOCK.top + 0.011);
          color.copy(low).lerp(high, Math.min(1, move.speed[i] / MAX_FEED));
          feedColors.push(color.r, color.g, color.b);
        }
        grooveTimes.push(move.t[b]);
        for (const [i, side] of [[a, -1], [a, 1], [b, 1], [a, -1], [b, 1], [b, -1]]) {
          const x = move.xyz[3 * i] + move.displacement[3 * i];
          const y = move.xyz[3 * i + 1] + move.displacement[3 * i + 1];
          groove.push(move.xyz[3 * i] + side * TOOL_RADIUS, move.xyz[3 * i + 1], STOCK.top + 0.00045);
          surface.push(x + side * TOOL_RADIUS, y, STOCK.top + 0.0008);
          const ratio = move.error[i] / tolerance;
          color.copy(onTarget).lerp(above, Math.min(1, Math.max(0, (ratio - 0.72) / 0.45)));
          errorColors.push(color.r, color.g, color.b);
        }
      }
    }
    feedLine.geometry.dispose();
    feedLine.geometry = new LineSegmentsGeometry().setPositions(positions).setColors(feedColors);
    feedLine.userData.hasData = positions.length > 0;
    milledGroove.geometry.dispose();
    milledGroove.geometry = new THREE.BufferGeometry();
    milledGroove.geometry.setAttribute('position', new THREE.Float32BufferAttribute(groove, 3));
    milledGroove.geometry.computeVertexNormals();
    milledGroove.geometry.setDrawRange(0, 0);

    errorMap.geometry.dispose();
    errorMap.geometry = new THREE.BufferGeometry();
    errorMap.geometry.setAttribute('position', new THREE.Float32BufferAttribute(surface, 3));
    errorMap.geometry.setAttribute('color', new THREE.Float32BufferAttribute(errorColors, 3));
  }

  let spinAngle = 0;
  function setFrame(q, xyz, C, t = 0, cutting = false) {
    const { links: poses, flange } = linkPoses(q);
    links.forEach((link, i) => { link.matrix.set(...poses[i]); link.matrixWorldNeedsUpdate = true; });
    spindle.matrix.set(...flange);
    spindle.matrixWorldNeedsUpdate = true;
    if (cutting) spinAngle += 0.65;
    rotor.rotation.z = spinAngle;

    // Reveal milled groove up to current time t
    let quads = 0;
    while (quads < grooveTimes.length && grooveTimes[quads] <= t) ++quads;
    milledGroove.geometry.setDrawRange(0, quads * 6);

    // Chip spray when engaged in stock
    chips.visible = cutting;
    if (cutting) {
      for (let i = 0; i < chipCount; ++i) {
        const s = chipSeeds[i];
        const u = (t * 6.5 + s.phase) % 1;
        const r = TOOL_RADIUS + s.speed * u;
        chipPos[3 * i] = xyz[0] + r * Math.cos(s.angle);
        chipPos[3 * i + 1] = xyz[1] + r * Math.sin(s.angle);
        chipPos[3 * i + 2] = STOCK.top + 0.002 + s.lift * u - 0.045 * u * u;
      }
      chipGeo.attributes.position.needsUpdate = true;
    }

    const scaled = Float64Array.from(C, entry => entry * 24000); // magnified for clear 3D inspection
    ellipsoidGroup.matrix.set(
      scaled[0], scaled[3], scaled[6], xyz[0],
      scaled[1], scaled[4], scaled[7], xyz[1],
      scaled[2], scaled[5], scaled[8], xyz[2],
      0, 0, 0, 1,
    );
    ellipsoidGroup.matrixWorldNeedsUpdate = true;
  }

  function showLayers(feed, map, compliance) {
    feedLine.visible = feed && !!feedLine.userData.hasData;
    errorMap.visible = map;
    milledGroove.visible = !map;
    ellipsoidGroup.visible = compliance;
  }

  function applyTheme() {
    const style = getComputedStyle(document.documentElement);
    const get = name => style.getPropertyValue(name).trim();
    scene.background.set(get('--scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(get('--floor'));
    grid.material.color.set(get('--floor-grid'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();
  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.fov = THREE.MathUtils.clamp(43 / camera.aspect, 35, 57);
    camera.updateProjectionMatrix();
  }).observe(canvas);
  return { setView, setProfile, showLayers, setFrame, render() { orbit.update(); renderer.render(scene, camera); } };
}

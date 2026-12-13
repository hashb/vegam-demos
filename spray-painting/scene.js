import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { TCP_OFFSET, UR5_CHAIN, linkPoses } from '../bin-picking/kinematics.js';
import { DOOR, SEDAN, STANDOFF } from './cell.js';
import { COLS, ROWS, createFilm, paintPixels } from './coating.js';

export async function createScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog(0xffffff, 5.5, 11);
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
  orbit.maxDistance = 8;
  function setView(close = false) {
    orbit.target.set(close ? 0.84 : 1.02, close ? 0 : 0.22, close ? DOOR.z : 0.94);
    if (close) camera.position.set(-0.22, -0.96, 1.44);
    else camera.position.set(-2.65, -3.55, 2.38);
    orbit.update();
  }
  setView();
  scene.add(new THREE.HemisphereLight(0xf0f6ff, 0x7d807c, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(-0.4, -0.9, 3.3);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.normalBias = 0.004;
  Object.assign(sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3, near: 0.5, far: 6 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xdcecff, 0.65);
  fill.position.set(2, 1, 2);
  scene.add(fill);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshStandardMaterial({ roughness: 0.95 }));
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(12, 48, 0xffffff, 0xffffff);
  grid.material.transparent = true;
  grid.material.toneMapped = false;
  grid.material.opacity = 0.26;
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  scene.add(grid);

  const material = (color, metalness = 0.12, roughness = 0.49) => new THREE.MeshStandardMaterial({ color, metalness, roughness });
  const steel = material(0x747e85, 0.68, 0.37), alloy = material(0xc5cbd0, 0.62, 0.4);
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

  cylinder(scene, 0.098, 0.904, black, [0, 0, 0.452]);
  cylinder(scene, 0.138, 0.018, steel, [0, 0, 0.009]);
  cylinder(scene, 0.109, 0.018, steel, [0, 0, 0.9054]);
  const brass = material(0xc69b56, 0.66, 0.26);
  const blue = material(0x135c9c, 0.43, 0.35);
  const tube = (parent, points, radius, mat) => mesh(parent,
    new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points.map(p => new THREE.Vector3(...p))), 36, radius, 10),
    mat, [0, 0, 0]);

  // The car is held on a low platform with the front door at nozzle height.
  box(scene, [2.35, 5.12, 0.19], enamel, [SEDAN.x, SEDAN.y, SEDAN.lift - 0.10], 0.035);
  for (const x of [SEDAN.x - 0.86, SEDAN.x + 0.86]) {
    box(scene, [0.46, 4.95, 0.024], jaw, [x, SEDAN.y, SEDAN.lift - 0.01]);
    for (const y of [SEDAN.y - 1.64, SEDAN.y + 1.64]) {
      box(scene, [0.25, 0.15, 0.19], steel, [x, y, 0.105]);
    }
  }
  const pixels = new Uint8Array(COLS * ROWS * 4);
  const texture = new THREE.DataTexture(pixels, COLS, ROWS);
  texture.flipY = true;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.magFilter = texture.minFilter = THREE.LinearFilter;
  const heatmap = { value: false };
  const loader = new GLTFLoader();
  const [assets, { scene: sedan }] = await Promise.all([
    Promise.all(UR5_CHAIN.map(({ link }) => loader.loadAsync(`../assets/ur5/${link}.glb`))),
    loader.loadAsync('../assets/automotive/sedan.glb'),
  ]);
  sedan.position.set(SEDAN.x, SEDAN.y, SEDAN.lift);
  const axes = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0),
  );
  sedan.setRotationFromMatrix(axes);
  sedan.traverse(o => {
    if (!o.isMesh) return;
    o.castShadow = o.receiveShadow = true;
    if (!o.name.startsWith('Watertight_14-station_body_shell') || o.material.name !== 'paint') return;
    o.material = o.material.clone();
    // Use the original body triangles. Project the raster into the actual
    // door surface so door curvature, trim and reflections stay visible.
    o.material.onBeforeCompile = shader => {
      shader.uniforms.coating = { value: texture };
      shader.uniforms.heatmap = heatmap;
      shader.vertexShader = 'varying vec3 coatingPoint;\n' + shader.vertexShader.replace(
        '#include <begin_vertex>',
        '#include <begin_vertex>\ncoatingPoint = (modelMatrix * vec4(transformed, 1.0)).xyz;',
      );
      shader.fragmentShader = 'uniform sampler2D coating; uniform bool heatmap; varying vec3 coatingPoint;\n' +
        shader.fragmentShader.replace('#include <map_fragment>', `
          #include <map_fragment>
          vec2 uvCoating = vec2(0.5 - coatingPoint.y / ${DOOR.width.toFixed(6)},
            0.5 + (coatingPoint.z - ${DOOR.z.toFixed(6)}) / ${DOOR.height.toFixed(6)});
          if (coatingPoint.x < 1.02 && all(greaterThanEqual(uvCoating, vec2(0.0))) &&
              all(lessThanEqual(uvCoating, vec2(1.0)))) {
            vec4 deposit = texture2D(coating, uvCoating);
            float distanceToEdge = min(min(uvCoating.x, uvCoating.y), min(1.0 - uvCoating.x, 1.0 - uvCoating.y));
            float edge = heatmap ? 1.0 : smoothstep(0.0, 0.055, distanceToEdge);
            diffuseColor.rgb = mix(diffuseColor.rgb, deposit.rgb, edge * deposit.a);
          }
        `);
    };
  });
  scene.add(sedan);
  const links = assets.map(({ scene: link }) => {
    link.traverse(o => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    link.matrixAutoUpdate = false;
    scene.add(link);
    return link;
  });
  const gun = new THREE.Group();
  gun.matrixAutoUpdate = false;
  scene.add(gun);
  // Powered valve block, air cap and separate fluid and atomizing-air lines.
  for (const [r, length, h, mat, sides] of [
    [0.037, 0.014, 0.007, steel], [0.031, 0.007, 0.017, black],
    [0.023, 0.037, 0.038, alloy], [0.031, 0.013, 0.058, jaw],
    [0.028, 0.05, 0.134, blue], [0.025, 0.007, 0.162, steel],
    [0.024, 0.022, 0.176, alloy, 12], [0.022, 0.007, 0.189, black],
    [0.023, 0.009, 0.197, brass], [0.015, 0.008, 0.205, alloy],
    [0.006, 0.007, 0.2115, brass],
  ]) cylinder(gun, r, length, mat, [0, 0, h], sides);
  box(gun, [0.068, 0.061, 0.055], blue, [0, 0, 0.09], 0.007);
  for (const sign of [-1, 1]) {
    box(gun, [0.008, 0.013, 0.016], brass, [sign * 0.017, 0, 0.207], 0.002);
    for (const h of [0.075, 0.105]) {
      cylinder(gun, 0.004, 0.004, alloy, [sign * 0.035, -0.012, h], 6).rotation.y = Math.PI / 2;
    }
    const a = sign * 0.014;
    cylinder(gun, 0.009, 0.017, brass, [a, 0.038, 0.091], 6).rotation.x = Math.PI / 2;
    cylinder(gun, 0.007, 0.01, black, [a, 0.05, 0.091]).rotation.x = Math.PI / 2;
    tube(gun, [[a, 0.055, 0.091], [a, 0.088, 0.083], [a, 0.11, 0.035],
      [a, 0.086, -0.025], [a, 0.045, -0.046]], 0.0045, sign < 0 ? black : blue);
  }
  for (let i = 0; i < 32; ++i) {
    const a = i * Math.PI / 16;
    cylinder(gun, 0.0008, 0.008, brass, [0.023 * Math.cos(a), 0.023 * Math.sin(a), 0.197], 6);
  }

  // An elliptical mist plume, attached to the nozzle and gated by the same
  // edge events as the deposition model.
  const drops = new Float32Array(3 * 2700);
  for (let i = 0; i < drops.length; i += 3) {
    const r = Math.sqrt(-2 * Math.log(1 - Math.random())), angle = Math.random() * 2 * Math.PI;
    drops[i] = r * Math.cos(angle) * 0.012;
    drops[i + 1] = r * Math.sin(angle) * 0.034;
    drops[i + 2] = Math.random();
  }
  const cloud = new THREE.BufferGeometry();
  cloud.setAttribute('position', new THREE.BufferAttribute(drops, 3));
  const mist = new THREE.Points(cloud, new THREE.ShaderMaterial({
    transparent: true, depthWrite: false,
    uniforms: { phase: { value: 0 }, lengthM: { value: STANDOFF }, nozzle: { value: TCP_OFFSET } },
    vertexShader: `uniform float phase, lengthM, nozzle;
      void main() {
        float u = fract(position.z + phase);
        vec4 p = modelViewMatrix * vec4(position.xy * u, nozzle + u * lengthM, 1.);
        gl_Position = projectionMatrix * p;
        gl_PointSize = clamp(4. / -p.z, 1.5, 9.);
      }`,
    fragmentShader: `void main() {
        float r = length(gl_PointCoord - vec2(.5));
        gl_FragColor = vec4(.12, .51, .88, .24 * (1. - smoothstep(.0, .5, r)));
      }`,
  }));
  mist.frustumCulled = false;
  gun.add(mist);
  // 3D raster toolpath: spray passes in active mode color, rounded turnarounds muted.
  let pathVisible = true;
  const sprayPathMat = new LineMaterial({ linewidth: 2.3, toneMapped: false });
  const turnPathMat = new LineMaterial({ linewidth: 1.4, transparent: true, opacity: 0.55, toneMapped: false });
  const sprayPath = new LineSegments2(new LineSegmentsGeometry(), sprayPathMat);
  const turnPath = new LineSegments2(new LineSegmentsGeometry(), turnPathMat);
  sprayPath.visible = turnPath.visible = false;
  scene.add(sprayPath, turnPath);

  let through;
  function setProfile(move) {
    through = createFilm(move);
    const onSegs = [], offSegs = [];
    const n = move.t.length;
    const step = Math.max(1, Math.floor(n / 600));
    for (let i = 0; i < n - 1; i += step) {
      const j = Math.min(i + step, n - 1);
      const tMid = 0.5 * (move.t[i] + move.t[j]);
      const spraying = move.passes.some(([a, b]) => tMid >= a && tMid <= b);
      (spraying ? onSegs : offSegs).push(
        move.xyz[3 * i], move.xyz[3 * i + 1], move.xyz[3 * i + 2],
        move.xyz[3 * j], move.xyz[3 * j + 1], move.xyz[3 * j + 2],
      );
    }
    for (const [line, segs] of [[sprayPath, onSegs], [turnPath, offSegs]]) {
      line.geometry.dispose();
      line.geometry = new LineSegmentsGeometry();
      line.userData.hasData = segs.length > 0;
      line.visible = pathVisible && line.userData.hasData;
      if (line.userData.hasData) line.geometry.setPositions(segs);
    }
  }
  function showPath(v) {
    pathVisible = v;
    for (const line of [sprayPath, turnPath]) line.visible = v && !!line.userData.hasData;
  }
  function setFrame(move, sample, spraying, map) {
    const { links: poses, flange } = linkPoses(move.q.subarray(sample * 6, sample * 6 + 6));
    links.forEach((link, i) => { link.matrix.set(...poses[i]); link.matrixWorldNeedsUpdate = true; });
    gun.matrix.set(...flange);
    gun.matrixWorldNeedsUpdate = true;
    mist.visible = spraying && !map;
    mist.material.uniforms.phase.value = move.t[sample] * 13;
    heatmap.value = map;
    paintPixels(map ? move.film : through(sample), pixels, map);
    texture.needsUpdate = true;
  }
  function applyTheme() {
    const style = getComputedStyle(document.body);
    const get = name => style.getPropertyValue(name).trim();
    scene.background.set(get('--scene'));
    scene.fog.color.copy(scene.background);
    floor.material.color.set(get('--floor'));
    grid.material.color.set(get('--floor-grid'));
    sprayPathMat.color.set(get('--series') || get('--series-vegam'));
    turnPathMat.color.set(get('--muted'));
  }
  window.addEventListener('themechange', applyTheme);
  applyTheme();
  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.fov = THREE.MathUtils.clamp(43 / camera.aspect, 35, 57);
    // Keep the moving arm clear of the status readout on narrow screens.
    if (w < 640) camera.setViewOffset(w, h, 0, -0.13 * h, w, h);
    else camera.clearViewOffset();
    camera.updateProjectionMatrix();
  }).observe(canvas);
  return { setView, setProfile, showPath, applyTheme, setFrame, render() { orbit.update(); renderer.render(scene, camera); } };
}

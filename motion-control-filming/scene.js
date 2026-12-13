import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { ShaderPass } from 'three/addons/postprocessing/ShaderPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { UR5_CHAIN } from '../bin-picking/kinematics.js';
import { linkPoses, CAMERA_MOUNT } from '../inspection/robot.js';
import { MILK, CUP_RADIUS, DROP_HEIGHT, FALL_TIME, FOCAL_LENGTH, SENSOR } from './cell.js';

export async function createScene(canvas, filmCanvas) {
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
  orbit.maxDistance = 5;
  function setView() {
    orbit.target.set(0.32, -0.12, 0.94);
    camera.position.set(1.38, -1.85, 1.61);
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
  const black = material(0x27343c), jaw = material(0x455461, 0.6);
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
  const [cx, cy, milkZ] = MILK;
  const rose = material(0xd28180, 0.03, 0.73);
  const cream = material(0xfff4e6, 0.02, 0.31);
  box(scene, [0.67, 0.84, 0.05], rose, [0.75, 0.075, 0.70]);
  for (const x of [0.48, 1.01]) {
    for (const y of [-0.29, 0.44]) box(scene, [0.043, 0.043, 0.67], jaw, [x, y, 0.337]);
  }
  box(scene, [0.035, 0.88, 0.64], rose, [1.08, 0.075, 1.04], 0.018);
  cylinder(scene, 0.105, 0.09, material(0xe8aeaa), [cx, cy, 0.768]);
  cylinder(scene, CUP_RADIUS - 0.002, 0.095, cream, [cx, cy, milkZ - 0.0475], 64);
  const glass = new THREE.MeshPhysicalMaterial({ color: 0xf5eced, transparent: true,
    opacity: 0.31, roughness: 0.17, metalness: 0.13, side: THREE.DoubleSide, depthWrite: false });
  const cup = mesh(scene, new THREE.CylinderGeometry(CUP_RADIUS, CUP_RADIUS, 0.11, 64, 1, true),
    glass, [cx, cy, milkZ - 0.043]);
  cup.rotation.x = Math.PI / 2;
  cup.castShadow = false;
  mesh(scene, new THREE.TorusGeometry(CUP_RADIUS - 0.001, 0.0022, 10, 64), alloy, [cx, cy, milkZ + 0.012]);
  const flash = new THREE.PointLight(0xffece0, 0, 2, 2);
  flash.position.set(cx - 0.17, cy - 0.24, milkZ + 0.27);
  scene.add(flash);

  const load = new GLTFLoader();
  const [meshes, { scene: berryMesh }] = await Promise.all([
    Promise.all(UR5_CHAIN.map(({ link }) => load.loadAsync(`../assets/ur5/${link}.glb`))),
    load.loadAsync('../assets/ycb/012_strawberry.glb'),
  ]);
  const rig = new THREE.Group();
  scene.add(rig);
  const links = meshes.map(({ scene: link }) => {
    link.traverse(o => { if (o.isMesh) o.castShadow = o.receiveShadow = true; });
    link.matrixAutoUpdate = false;
    rig.add(link);
    return link;
  });
  const cameraBody = new THREE.Group();
  cameraBody.matrixAutoUpdate = false;
  rig.add(cameraBody);
  cylinder(cameraBody, 0.034, CAMERA_MOUNT.plate, steel, [0, 0, 0.008]);
  box(cameraBody, [0.085, 0.074, CAMERA_MOUNT.body], black, [0, 0, 0.047], 0.006);
  for (let i = 0; i < 6; ++i) {
    box(cameraBody, [0.074, 0.002, 0.002], jaw, [0, -0.037, 0.023 + 0.009 * i], 0.001);
  }
  cylinder(cameraBody, 0.031, 0.039, jaw, [0, 0, 0.098]);
  cylinder(cameraBody, 0.035, 0.009, black, [0, 0, 0.119]);
  cylinder(cameraBody, 0.026, 0.002, material(0x12495b, 0.73, 0.13), [0, 0, 0.123]);
  const berry = new THREE.Group();
  berryMesh.position.set(0.001, -0.016, -0.023);
  berry.add(berryMesh);
  berry.traverse(o => { if (o.isMesh) o.castShadow = true; });
  scene.add(berry);

  // A deterministic, illustrative splash with a crown and ballistic drops.
  const lobes = 90;
  const vertices = new Float32Array((lobes + 1) * 6);
  const faces = [];
  for (let i = 0; i < lobes; ++i) {
    const j = 2 * i;
    faces.push(j, j + 2, j + 1, j + 2, j + 3, j + 1);
  }
  const crownGeometry = new THREE.BufferGeometry();
  crownGeometry.setIndex(faces);
  crownGeometry.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
  const crown = mesh(scene, crownGeometry, new THREE.MeshStandardMaterial({
    color: 0xfff9ee, roughness: 0.27, side: THREE.DoubleSide,
  }), MILK);
  crown.frustumCulled = false;
  crown.castShadow = false;
  const dropGeo = new THREE.SphereGeometry(1, 8, 6);
  const droplets = Array.from({ length: 28 }, (_, i) => {
    const drop = mesh(scene, dropGeo, cream, MILK);
    drop.castShadow = false;
    return { drop, angle: i * 2.39996, speed: 0.15 + 0.14 * Math.sin(i * 6.7) ** 2,
      launch: 0.53 + 0.82 * Math.cos(i * 3.41) ** 2 };
  });

  const film = new THREE.WebGLRenderer({ canvas: filmCanvas, antialias: true });
  film.setSize(SENSOR.width, SENSOR.height, false);
  film.toneMapping = renderer.toneMapping;
  const optical = new THREE.PerspectiveCamera(
    THREE.MathUtils.radToDeg(2 * Math.atan(SENSOR.height / (2 * FOCAL_LENGTH))),
    SENSOR.width / SENSOR.height, 0.012, 13,
  );
  const composer = new EffectComposer(film, new THREE.WebGLRenderTarget(SENSOR.width, SENSOR.height, {
    samples: 4, type: THREE.HalfFloatType,
  }));
  composer.addPass(new RenderPass(scene, optical));
  const blur = new ShaderPass({
    uniforms: { tDiffuse: { value: null }, drift: { value: new THREE.Vector2() } },
    vertexShader: `varying vec2 uvSensor;
      void main() { uvSensor = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.); }`,
    fragmentShader: `uniform sampler2D tDiffuse; uniform vec2 drift; varying vec2 uvSensor;
      void main() {
        vec4 color = vec4(0.);
        for (int i = 0; i < 9; i++) color += texture2D(tDiffuse, uvSensor + drift * (float(i) / 8. - .5));
        gl_FragColor = color / 9.;
      }`,
  });
  composer.addPass(blur);
  composer.addPass(new OutputPass());
  const shotBackground = new THREE.Color(0xc46d72);
  const cellBackground = scene.background;
  const cellEnvironment = scene.environment;
  let renderFilm = false;

  function setFrame(q, time, events, exposure, drift) {
    const pose = linkPoses(q);
    links.forEach((link, i) => { link.matrix.set(...pose.links[i]); link.matrixWorldNeedsUpdate = true; });
    cameraBody.matrix.set(...pose.flange);
    cameraBody.matrixWorldNeedsUpdate = true;
    optical.position.set(pose.camera[3], pose.camera[7], pose.camera[11]);
    optical.up.set(-pose.camera[1], -pose.camera[5], -pose.camera[9]);
    optical.lookAt(optical.position.clone().add(new THREE.Vector3(pose.camera[2], pose.camera[6], pose.camera[10])));
    const fall = Math.min(FALL_TIME, Math.max(0, time - events.release));
    const impact = time - events.splash;
    const sink = Math.min(0.07, Math.max(0, impact * 0.62));
    berry.position.set(cx, cy, milkZ + 0.013 + DROP_HEIGHT - 4.905 * fall * fall - sink);
    berry.rotation.set(0.32 + fall * 3.1, -0.63 + 2 * fall, 0.2);
    berry.visible = impact < 0.15;
    const sinceFlash = time - events.flash;
    flash.intensity = sinceFlash >= 0 && sinceFlash < 0.09 ? 8 * Math.exp(-35 * sinceFlash) : 0;
    crown.visible = impact >= 0 && impact < 0.26;
    if (crown.visible) {
      const rim = 0.013 + Math.min(0.045, impact * 0.34);
      const height = Math.max(0, 0.013 + 0.85 * impact - 4.3 * impact * impact);
      for (let i = 0; i <= lobes; ++i) {
        const angle = i * Math.PI * 2 / lobes;
        const lift = height * (0.73 + 0.18 * Math.cos(9 * angle) + 0.09 * Math.sin(5 * angle));
        vertices.set([
          rim * 0.63 * Math.cos(angle), rim * 0.63 * Math.sin(angle), 0.001,
          rim * Math.cos(angle), rim * Math.sin(angle), lift,
        ], i * 6);
      }
      crownGeometry.attributes.position.needsUpdate = true;
      crownGeometry.computeVertexNormals();
    }
    for (const { drop, angle, speed, launch } of droplets) {
      const h = 0.005 + launch * impact - 4.905 * impact ** 2;
      drop.visible = impact > 0 && h > 0;
      const r = 0.012 + speed * impact;
      drop.position.set(cx + r * Math.cos(angle), cy + r * Math.sin(angle), milkZ + h);
      drop.scale.set(0.0018, 0.0019, 0.0034);
    }
    blur.uniforms.drift.value.set(exposure * drift[0] / SENSOR.width, -exposure * drift[1] / SENSOR.height);
    renderFilm = true;
  }
  function applyTheme() {
    const style = getComputedStyle(document.documentElement);
    const get = name => style.getPropertyValue(name).trim();
    cellBackground.set(get('--scene'));
    scene.fog.color.copy(cellBackground);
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
    camera.fov = THREE.MathUtils.clamp(43 / camera.aspect, 36, 66);
    camera.updateProjectionMatrix();
  }).observe(canvas);
  return { setView, setFrame, render() {
    orbit.update();
    renderer.render(scene, camera);
    if (renderFilm) {
      rig.visible = false;
      grid.visible = floor.visible = false;
      scene.background = shotBackground;
      scene.environment = null;
      composer.render();
      scene.environment = cellEnvironment;
      scene.background = cellBackground;
      grid.visible = floor.visible = true;
      rig.visible = true;
      renderFilm = false;
    }
  } };
}

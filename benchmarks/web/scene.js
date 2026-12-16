import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { linkPoses, UR5_CHAIN } from '../../bin-picking/kinematics.js';

// The gallery's UR5 meshes are a visual proxy. The solver uses the UR5e inputs.
export async function createView(canvas) {
  const loader = new GLTFLoader();
  const models = await Promise.all(UR5_CHAIN.map(j => loader.loadAsync('../assets/ur5/' + j.link + '.glb')));
  const renderer = new THREE.WebGLRenderer({canvas, antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.8;
  pmrem.dispose();

  const ground = UR5_CHAIN[0].xyz[2];
  const camera = new THREE.PerspectiveCamera(31, 1, 0.03, 15);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.maxPolarAngle = Math.PI / 2 - 0.04;
  controls.minDistance = 0.65;
  controls.maxDistance = 3.8;
  controls.enablePan = false;
  controls.target.set(0, 0.26, ground + 0.265);
  camera.position.set(1.29, -0.68, ground + 1.03);
  controls.update();
  controls.saveState();

  const links = models.map(({scene: mesh}) => {
    const frame = new THREE.Group();
    frame.matrixAutoUpdate = false;
    mesh.traverse(o => {
      if (!o.isMesh) return;
      o.castShadow = o.receiveShadow = true;
      o.material.metalness = 0.23;
      o.material.roughness = 0.42;
      if (o.material.color.b > o.material.color.r * 1.4) o.material.color.set(0x57addd);
    });
    frame.add(mesh);
    scene.add(frame);
    return frame;
  });
  const sun = new THREE.DirectionalLight(0xfff8ec, 2.1);
  sun.position.set(1, 1.2, 3.5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048,2048);
  Object.assign(sun.shadow.camera, {left:-1.5, right:1.5, top:1.5, bottom:-1.5, near:0.2, far:6});
  sun.shadow.bias = -0.00025;
  sun.shadow.normalBias = 0.002;
  scene.add(sun, new THREE.HemisphereLight(0xf3f8ff,0xacc1df,1.15));
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(30,30), new THREE.ShadowMaterial({opacity:0.14}));
  floor.position.z = ground - 0.002;
  floor.receiveShadow = true;
  const grid = new THREE.GridHelper(20, 160, 0x8a9cba, 0x8a9cba);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = ground - 0.001;
  grid.material.transparent = true;
  grid.material.opacity = 0.3;
  grid.material.toneMapped = false;
  scene.add(floor, grid);
  const material = new THREE.MeshBasicMaterial({toneMapped:false});
  const trail = new THREE.Mesh(new THREE.BufferGeometry(), material);
  const markers = [0, 1].map(() => new THREE.Mesh(new THREE.SphereGeometry(.012, 20, 12), material));
  scene.add(trail, ...markers);
  const render = () => renderer.render(scene, camera);
  function theme() {
    const style = getComputedStyle(canvas);
    scene.background = new THREE.Color(style.getPropertyValue('--floor').trim());
    scene.fog = new THREE.Fog(scene.background, 1.7, 3.5);
    material.color.set(style.getPropertyValue('--blue').trim());
    render();
  }
  function resize() {
    const {clientWidth:w, clientHeight:h} = canvas;
    camera.aspect = w/h;
    camera.fov = Math.max(31, 43 / camera.aspect);
    camera.updateProjectionMatrix();
    renderer.setSize(w,h,false);
    render();
  }
  controls.addEventListener('change', render);
  window.addEventListener('themechange', theme);
  new ResizeObserver(resize).observe(canvas);
  resize();
  theme();
  return {
    reset: () => controls.reset(),
    path(samples) {
      const points = [];
      for (let i = 0; i < samples.t.length; i += 5) {
        const {flange:m} = linkPoses(samples.q.subarray(i*6, i*6+6));
        points.push(new THREE.Vector3(m[3],m[7],m[11]));
      }
      const end = linkPoses(samples.q.slice(-6)).flange;
      points.push(new THREE.Vector3(end[3],end[7],end[11]));
      trail.geometry.dispose();
      trail.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), 200, .0035, 8);
      markers[0].position.copy(points[0]);
      markers[1].position.copy(points.at(-1));
    },
    pose(q) {
      linkPoses(q).links.forEach((m, i) => {
        links[i].matrix.set(...m);
        links[i].matrixWorldNeedsUpdate = true;
      });
      render();
    },
  };
}

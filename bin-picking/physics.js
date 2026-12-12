// Rapier physics of the items: they are dropped into a tote, picked by the
// suction cup (kinematic while attached), and released into the other tote.
import RAPIER from 'rapier';
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { TOTE, TOTES, obstacles } from './cell.js';

export const ITEM_NAMES = [
  '003_cracker_box', '004_sugar_box', '005_tomato_soup_can', '006_mustard_bottle',
  '007_tuna_fish_can', '008_pudding_box', '009_gelatin_box', '010_potted_meat_can',
  '011_banana', '012_strawberry', '013_apple', '017_orange', '025_mug', '036_wood_block',
  '056_tennis_ball', '061_foam_brick',
];

export async function createPhysics(scene) {
  await RAPIER.init();
  const world = new RAPIER.World({ x: 0, y: 0, z: -9.81 });
  world.timestep = 1 / 120;

  // Static geometry: the floor, the totes, the divider.
  const fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  world.createCollider(RAPIER.ColliderDesc.cuboid(5, 5, 0.05).setTranslation(0, 0, -0.05), fixed);
  for (const b of obstacles()) {
    world.createCollider(RAPIER.ColliderDesc.cuboid(...b.h).setTranslation(...b.c).setFriction(0.6), fixed);
  }

  // Item templates: mesh + convex hull points.
  const loader = new GLTFLoader();
  const templates = await Promise.all(ITEM_NAMES.map(async (name) => {
    const g = await loader.loadAsync(`../assets/ycb/${name}.glb`);
    const obj = g.scene;
    obj.updateMatrixWorld(true);
    const pts = [];
    const v = new THREE.Vector3();
    obj.traverse((o) => {
      if (!o.isMesh) return;
      o.castShadow = o.receiveShadow = true;
      const pos = o.geometry.attributes.position;
      const step = Math.max(1, Math.floor(pos.count / 400));
      for (let i = 0; i < pos.count; i += step) {
        v.fromBufferAttribute(pos, i).applyMatrix4(o.matrixWorld);
        pts.push(v.x, v.y, v.z);
      }
    });
    const box = new THREE.Box3().setFromObject(obj);
    const size = box.getSize(new THREE.Vector3());
    return { name, obj, hull: new Float32Array(pts), size };
  }));

  const items = [];  // { body, collider, mesh, name, size, state }

  function clearItems() {
    for (const it of items) {
      world.removeRigidBody(it.body);
      scene.remove(it.mesh);
    }
    items.length = 0;
  }

  // Distribute the drops across the tote. Starting several large hulls on
  // top of one another can launch them out of the cell on the first step.
  function spawn(toteKey, count) {
    const t = TOTES[toteKey];
    const [ix, iy] = TOTE.inner;
    const pool = templates.slice();
    for (let k = 0; k < count; ++k) {
      if (!pool.length) pool.push(...templates);
      const [tpl] = pool.splice(Math.floor(Math.random() * pool.length), 1);
      const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(
        (Math.random() - .5) * .7, (Math.random() - .5) * .7, Math.random() * Math.PI * 2));
      const x = t.center[0] + (k % 2 ? 1 : -1) * (ix * .21 + (Math.random() - .5) * .03);
      const y = t.center[1] + ([0, 3].includes(k % 4) ? 1 : -1) * iy * .2;
      const z = t.top + .21 + k * .085;
      const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(x, y, z).setRotation(q).setLinearDamping(0.1).setAngularDamping(0.3)
        .setCcdEnabled(true));
      const desc = RAPIER.ColliderDesc.convexHull(tpl.hull);
      desc.setDensity(250).setFriction(0.7).setRestitution(0.05);
      const collider = world.createCollider(desc, body);
      const mesh = tpl.obj.clone(true);
      scene.add(mesh);
      items.push({ body, collider, mesh, name: tpl.name, size: tpl.size.clone(), state: 'free' });
    }
  }

  function sync() {
    for (const it of items) {
      const p = it.body.translation(), r = it.body.rotation();
      it.mesh.position.set(p.x, p.y, p.z);
      it.mesh.quaternion.set(r.x, r.y, r.z, r.w);
    }
  }

  let acc = 0;
  function step(dt) {
    acc += dt;
    let n = 0;
    while (acc >= world.timestep && n < 8) {
      world.step();
      acc -= world.timestep;
      ++n;
    }
    if (n === 8) acc = 0;
    sync();
  }

  function inTote(it, toteKey) {
    const t = TOTES[toteKey];
    const p = it.body.translation();
    return Math.abs(p.x - t.center[0]) < TOTE.inner[0] / 2 + 0.02 &&
      Math.abs(p.y - t.center[1]) < TOTE.inner[1] / 2 + 0.02 && p.z > t.top - 0.02 && p.z < t.top + 0.4;
  }

  function settled(toteKey) {
    return items.filter((it) => it.state === 'free' && inTote(it, toteKey))
      .every((it) => {
        const v = it.body.linvel(), w = it.body.angvel();
        return Math.hypot(v.x, v.y, v.z) < 0.03 && Math.hypot(w.x, w.y, w.z) < 0.3;
      });
  }

  // Grasp candidates in a tote: rays straight down on a grid; a hit counts if
  // the surface faces up (within maxTilt) and the cup fits on it. Returns the
  // best candidates, highest and most central first.
  function graspCandidates(toteKey, exclude = new Set(), maxTilt = 35) {
    const t = TOTES[toteKey];
    const [ix, iy] = TOTE.inner;
    const out = [];
    const cosMax = Math.cos((maxTilt * Math.PI) / 180);
    const n = 15, m = 11;
    for (let a = 0; a < n; ++a) for (let b = 0; b < m; ++b) {
      const x = t.center[0] + ((a + 0.5) / n - 0.5) * (ix - 0.04);
      const y = t.center[1] + ((b + 0.5) / m - 0.5) * (iy - 0.04);
      const ray = new RAPIER.Ray({ x, y, z: t.top + 0.6 }, { x: 0, y: 0, z: -1 });
      const hit = world.castRayAndGetNormal(ray, 1.0, true);
      if (!hit) continue;
      const it = items.find((i) => i.collider.handle === hit.collider.handle);
      if (!it || it.state !== 'free' || exclude.has(it)) continue;
      const nrm = [hit.normal.x, hit.normal.y, hit.normal.z];
      if (nrm[2] < cosMax) continue;
      const z = t.top + 0.6 - hit.timeOfImpact;
      // Flatness: neighbour rays 1.5 cm away land on the same item at similar heights.
      let flat = true;
      for (const [dx, dy] of [[0.012, 0], [-0.012, 0], [0, 0.012], [0, -0.012]]) {
        const h2 = world.castRay(new RAPIER.Ray({ x: x + dx, y: y + dy, z: t.top + 0.6 }, { x: 0, y: 0, z: -1 }), 1.0, true);
        if (!h2 || h2.collider.handle !== hit.collider.handle || Math.abs(t.top + 0.6 - h2.timeOfImpact - z) > 0.012) { flat = false; break; }
      }
      if (!flat) continue;
      const c = it.body.translation();
      const off = Math.hypot(x - c.x, y - c.y);
      out.push({ item: it, point: [x, y, z], normal: nrm, score: z - 0.5 * off, at: [c.x, c.y, c.z] });
    }
    out.sort((p, q) => q.score - p.score);
    // One candidate per item (its best).
    const seen = new Set();
    return out.filter((c) => (seen.has(c.item) ? false : (seen.add(c.item), true)));
  }

  // Attach: the item follows the TCP (kinematic) with its current offset.
  const tcpInv = new THREE.Matrix4(), rel = new THREE.Matrix4(), cur = new THREE.Matrix4();
  const pos = new THREE.Vector3(), quat = new THREE.Quaternion(), scl = new THREE.Vector3();
  function attach(it, tcpMatrix) {
    it.state = 'held';
    it.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
    const p = it.body.translation(), r = it.body.rotation();
    cur.compose(pos.set(p.x, p.y, p.z), quat.set(r.x, r.y, r.z, r.w), scl.set(1, 1, 1));
    tcpInv.copy(tcpMatrix).invert();
    it.offset = new THREE.Matrix4().multiplyMatrices(tcpInv, cur);
  }
  function carry(it, tcpMatrix) {
    rel.multiplyMatrices(tcpMatrix, it.offset).decompose(pos, quat, scl);
    it.body.setNextKinematicTranslation(pos);
    it.body.setNextKinematicRotation(quat);
  }
  function release(it, velocity) {
    it.state = 'free';
    it.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    it.body.setLinvel({ x: velocity[0], y: velocity[1], z: velocity[2] }, true);
    it.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
  }

  // Height of an item below the cup, for clearance (its largest extent).
  function itemReach(it) {
    return Math.max(it.size.x, it.size.y, it.size.z);
  }

  // Whether a candidate's item is still where it was when it was chosen.
  function stillThere(cand, tol = 0.012) {
    if (cand.item.state !== 'free' || !items.includes(cand.item)) return false;
    const p = cand.item.body.translation();
    return Math.hypot(p.x - cand.at[0], p.y - cand.at[1], p.z - cand.at[2]) < tol;
  }

  // Items in a tote follow a moving container (kinematic), then are removed.
  function freeze(it) {
    it.state = 'shipping';
    it.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
    const p = it.body.translation();
    it.home = [p.x, p.y, p.z];
  }
  function shift(it, dx) {
    it.body.setNextKinematicTranslation({ x: it.home[0] + dx, y: it.home[1], z: it.home[2] });
  }
  function remove(it) {
    world.removeRigidBody(it.body);
    scene.remove(it.mesh);
    items.splice(items.indexOf(it), 1);
  }
  function itemsIn(toteKey) {
    return items.filter((it) => it.state === 'free' && inTote(it, toteKey));
  }

  function countIn(toteKey) {
    return items.filter((it) => it.state === 'free' && inTote(it, toteKey)).length;
  }

  return { world, items, freeze, shift, remove, itemsIn, spawn, clearItems, step, settled, graspCandidates, attach, carry, release, itemReach, countIn, inTote, stillThere };
}

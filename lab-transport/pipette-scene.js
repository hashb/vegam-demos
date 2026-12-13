import * as THREE from 'three';
import { BENCH } from './cell.js';
import { BEAKER, DESTINATION, PIPETTE, SOURCE, TIP_OFFSET } from './pipette-cell.js';

const WATER_COLOR = 0x1e84ba;

function pipetteGraduations(radius, barrelLength) {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 1024;
  const ink = canvas.getContext('2d');
  ink.fillStyle = '#304f62';
  ink.font = '29px system-ui, sans-serif';
  ink.textBaseline = 'middle';
  for (const x of [45, 301]) {
    ink.font = 'bold 34px system-ui, sans-serif';
    ink.fillText('20 mL', x, 41);
    ink.font = '29px system-ui, sans-serif';
    // Marks increase toward the tip. The 20 mL spacing follows the bore area.
    for (let mark = 0; mark <= 40; ++mark) {
      const y = 96 + mark * (760 / 40);
      ink.fillRect(x, y, mark % 10 === 0 ? 62 : mark % 2 === 0 ? 44 : 27, mark % 10 === 0 ? 3 : 2);
      if (mark % 10 === 0) ink.fillText(String(mark / 2), x + 74, y);
    }
  }
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = 4;
  const geometry = new THREE.CylinderGeometry(radius, radius, barrelLength, 48, 1, true);
  geometry.rotateX(-Math.PI / 2);
  const material = new THREE.MeshBasicMaterial({ map, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -1 });
  return new THREE.Mesh(geometry, material);
}

export function createPipetteTools({ scene, beaker, mesh, box, cylinder, mat, setRobot, tracking }) {
  const { barrelRadius, boreRadius, taperLength, nozzle } = PIPETTE;
  const porcelain = mat(0xe6ecea, 0.04);
  const polymer = mat(0x263947, 0.07);
  const accent = mat(0x28787b, 0.09);
  const alloy = mat(0x8c9da7, 0.64);
  const waterMaterial = new THREE.MeshPhysicalMaterial({ color: WATER_COLOR, roughness: 0.14, metalness: 0, clearcoat: 0.65 });
  const glass = new THREE.MeshPhysicalMaterial({ color: 0xe6f7ff, opacity: 0.35, transparent: true, depthWrite: false, roughness: 0.15, side: THREE.DoubleSide });

  const coaster = mat(0x486367, 0.05);
  const vesselWater = [SOURCE, DESTINATION].map((position, index) => {
    const station = new THREE.Group();
    station.position.set(...position);
    const model = beaker.clone(true);
    model.rotation.x = Math.PI / 2;
    station.rotation.z = index ? -0.45 : 0.38;
    model.traverse(part => {
      if (part.isMesh && part.material.transparent) part.renderOrder = 3;
    });
    station.add(model);
    const matMesh = mesh(station, new THREE.CircleGeometry(0.037, 48), coaster, [0, 0, 0.00035]);
    matMesh.castShadow = false;
    scene.add(station);
    const liquid = cylinder(station, BEAKER.radius * 0.98, 1, waterMaterial, [0, 0, 0]);
    liquid.castShadow = false;
    return liquid;
  });

  const head = new THREE.Group();
  head.matrixAutoUpdate = false;
  scene.add(head);
  cylinder(head, 0.034, 0.013, alloy, [0, 0, 0.0065]);
  box(head, [0.064, 0.057, 0.021], polymer, [-0.002, 0, 0.019]);
  // A generic powered pipette aid with a contoured shell, grip and controls.
  const profile = new THREE.Shape();
  profile.moveTo(0.034, 0.031);
  profile.quadraticCurveTo(0.051, 0.038, 0.045, 0.054);
  profile.quadraticCurveTo(0.044, 0.068, 0.027, 0.069);
  profile.lineTo(-0.027, 0.072);
  profile.quadraticCurveTo(-0.039, 0.087, -0.051, 0.131);
  profile.quadraticCurveTo(-0.057, 0.146, -0.073, 0.142);
  profile.lineTo(-0.087, 0.136);
  profile.quadraticCurveTo(-0.101, 0.130, -0.094, 0.111);
  profile.lineTo(-0.076, 0.054);
  profile.quadraticCurveTo(-0.071, 0.033, -0.050, 0.033);
  profile.closePath();
  const shell = new THREE.ExtrudeGeometry(profile, { depth: 0.036, bevelEnabled: true, bevelSegments: 4, steps: 1, bevelSize: 0.006, bevelThickness: 0.006, curveSegments: 18 });
  shell.rotateX(Math.PI / 2);
  shell.translate(0, 0.018, 0);
  mesh(head, shell, porcelain, [0, 0, 0]);
  box(head, [0.091, 0.044, 0.012], accent, [-0.018, 0, 0.033], 0.006);
  for (const y of [-0.024, 0.024]) {
    for (let i = 0; i < 3; ++i) box(head, [0.011, 0.002, 0.002], polymer, [-0.055, y, 0.046 + i * 0.004], 0.001);
  }
  const grip = box(head, [0.027, 0.045, 0.062], accent, [-0.076, 0, 0.104], 0.009);
  grip.rotation.y = 0.29;
  for (const z of [0.085, 0.105]) box(head, [0.018, 0.024, 0.012], polymer, [-0.042 - (z - 0.085) * 0.4, 0, z], 0.004);
  box(head, [0.037, 0.004, 0.017], polymer, [0.012, -0.024, 0.047], 0.003);
  const lamp = mat(0x5ebda8, 0);
  const led = cylinder(head, 0.0028, 0.0015, lamp, [0.024, -0.027, 0.047]);
  led.rotation.x = Math.PI / 2;
  cylinder(head, 0.020, 0.017, accent, [0, 0, 0.070]);
  cylinder(head, 0.012, 0.010, polymer, [0, 0, 0.078]);
  for (let i = 0; i < 3; ++i) cylinder(head, 0.018, 0.0011, porcelain, [0, 0, 0.066 + i * 0.0037]);

  const tube = new THREE.LatheGeometry([
    new THREE.Vector2(barrelRadius * 0.75, 0), new THREE.Vector2(barrelRadius, 0.020),
    new THREE.Vector2(barrelRadius, PIPETTE.glassLength - taperLength),
    new THREE.Vector2(0.0029, PIPETTE.glassLength - 0.015),
    new THREE.Vector2(0.0013, PIPETTE.glassLength - 0.002),
    new THREE.Vector2(0.0009, PIPETTE.glassLength),
  ], 48);
  tube.rotateX(Math.PI / 2);
  const glassTube = mesh(head, tube, glass, [0, 0, nozzle]);
  glassTube.castShadow = false;
  glassTube.renderOrder = 3;
  cylinder(head, barrelRadius + 0.00015, 0.0045, mat(0x5d90a1, 0.02), [0, 0, nozzle + 0.034]);
  // Cylinder UVs leave a short label margin above the 20 mL graduation span.
  const scaleLength = 20e-6 / (Math.PI * boreRadius ** 2) * (1024 / 760);
  const scale = pipetteGraduations(barrelRadius + 0.00014, scaleLength);
  scale.position.z = nozzle + 0.044 + scaleLength / 2;
  scale.renderOrder = 4;
  head.add(scale);
  const column = cylinder(head, boreRadius * 0.98, 1, waterMaterial, [0, 0, 0]);
  column.castShadow = false;
  const narrowRadius = 0.001;
  const wideRadius = boreRadius * 0.98;
  const radiusSlope = (wideRadius - narrowRadius) / taperLength;
  const taperCapacity = Math.PI * (wideRadius ** 3 - narrowRadius ** 3) / (3 * radiusSlope) * 1e6;
  const taper = new THREE.CylinderGeometry(narrowRadius, wideRadius, taperLength, 40);
  taper.rotateX(Math.PI / 2);
  const filledTip = mesh(head, taper, waterMaterial, [0, 0, TIP_OFFSET - taperLength / 2]);
  filledTip.castShadow = false;
  const taperPositions = taper.getAttribute('position');
  const taperWideRing = [];
  for (let i = 0; i < taperPositions.count; ++i) {
    if (taperPositions.getZ(i) < 0) taperWideRing.push([i, taperPositions.getX(i), taperPositions.getY(i)]);
  }
  let previousFill = 1;

  const stream = cylinder(scene, 0.0011, 1, waterMaterial, [0, 0, 0]);
  const drop = mesh(scene, new THREE.SphereGeometry(0.0027, 20, 14), waterMaterial, [0, 0, 0]);
  const spot = cylinder(scene, 0.009, 0.0006, waterMaterial, [0, 0, BENCH.top + 0.0004]);
  for (const object of [stream, drop, spot]) object.castShadow = false;
  const localTip = new THREE.Vector3(0, 0, TIP_OFFSET);
  const worldTip = new THREE.Vector3();
  const follow = new THREE.Vector3();
  const cameraOffset = new THREE.Vector3(-0.35, -0.39, 0.20);
  const waterHeight = ml => ml * 1e-6 / (Math.PI * BEAKER.radius ** 2);

  function setFrame({ q, volume, aspirated, delivered, phase, drip, dripAge }) {
    const { flange } = setRobot(q);
    head.matrix.set(...flange);
    head.matrixWorldNeedsUpdate = true;
    worldTip.copy(localTip).applyMatrix4(head.matrix);
    const height = Math.max(0, volume - taperCapacity) * 1e-6 / (Math.PI * boreRadius ** 2);
    column.visible = height > 0.0005;
    column.scale.z = Math.max(0.0005, height);
    column.position.z = TIP_OFFSET - taperLength - height / 2;
    filledTip.visible = volume > 0.001;
    const filledRadius = Math.cbrt(narrowRadius ** 3 + 3 * radiusSlope * Math.max(0, Math.min(volume, taperCapacity)) * 1e-6 / Math.PI);
    const fill = Math.min(1, (filledRadius - narrowRadius) / (wideRadius - narrowRadius));
    if (fill !== previousFill) {
      const radiusScale = filledRadius / wideRadius;
      for (const [i, x, y] of taperWideRing) {
        taperPositions.setX(i, radiusScale * x);
        taperPositions.setY(i, radiusScale * y);
      }
      taperPositions.needsUpdate = true;
      taper.computeVertexNormals();
      filledTip.scale.z = fill;
      filledTip.position.z = TIP_OFFSET - fill * taperLength / 2;
      previousFill = fill;
    }
    const sourceHeight = waterHeight(BEAKER.sourceVolume - aspirated);
    const destinationHeight = waterHeight(delivered);
    [sourceHeight, destinationHeight].forEach((h, i) => {
      vesselWater[i].visible = h > 0.0006;
      vesselWater[i].scale.z = h;
      vesselWater[i].position.z = BEAKER.bottom + h / 2;
    });
    lamp.emissive.setHex(phase === 'aspirate' || phase === 'dispense' ? 0x349a71 : 0x172f2b);

    const surface = DESTINATION[2] + BEAKER.bottom + destinationHeight;
    const streamLength = Math.max(0, worldTip.z - surface);
    stream.visible = phase === 'dispense' && volume > 0.01 && streamLength > 0.001;
    stream.scale.z = streamLength;
    stream.position.set(worldTip.x, worldTip.y, surface + streamLength / 2);
    drop.visible = spot.visible = false;
    if (drip && dripAge >= 0) {
      const [x, y, z] = drip.position, [vx, vy, vz] = drip.velocity;
      const flight = (vz + Math.sqrt(vz ** 2 + 2 * 9.81 * (z - BENCH.top))) / 9.81;
      if (dripAge < flight) {
        drop.visible = true;
        drop.position.set(x + vx * dripAge, y + vy * dripAge, z + vz * dripAge - 4.905 * dripAge ** 2);
        drop.scale.set(0.95, 0.95, 1.45);
      } else {
        spot.visible = true;
        spot.position.set(x + vx * flight, y + vy * flight, BENCH.top + 0.0005);
      }
    }
    follow.copy(worldTip).z += 0.115;
    tracking.update(follow);
  }
  return { setFrame, inspectTip() { tracking.start(follow, cameraOffset); } };
}

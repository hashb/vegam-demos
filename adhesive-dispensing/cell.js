import * as T from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { joints, flangeOffset, toolLength } from './kuka.js';
import { parts, table as origin, glassSurface } from './parts.js';
import glass from '../assets/workpieces/glass.js';

const pi = Math.PI;
const metal = (color, metalness = .35, roughness = .36) =>
  new T.MeshStandardMaterial({ color, metalness, roughness });
const trim = metal(0x242932), rubber = metal(0x13171d, .05);
const silver = metal(0xb7c2ca, .78, .28), steel = metal(0x535e6a, .72), gold = metal(0xe89832, .65);
const blue = metal(0x1560d0);

function frame(parent, x = 0, y = 0, z = 0) {
  const group = new T.Group();
  parent.add(group);
  group.position.set(x, y, z);
  return group;
}
function mesh(parent, geometry, mat, x, y, z) {
  const m = new T.Mesh(geometry, mat);
  m.position.set(x, y, z);
  m.castShadow = m.receiveShadow = true;
  parent.add(m);
  return m;
}
function box(parent, mat, x,y,z, w,d,h, radius = .006) {
  const geo = radius ? new RoundedBoxGeometry(w,d,h, 2, radius) : new T.BoxGeometry(w,d,h);
  return mesh(parent, geo, mat, x,y,z);
}
function cylinder(parent, mat, x,y,z, r,h, axis = 'z', end = r, n = 40) {
  const m = mesh(parent, new T.CylinderGeometry(end,r,h,n), mat, x,y,z);
  if (axis === 'z') m.rotation.x = pi/2;
  if (axis === 'x') m.rotation.z = -pi/2;
  return m;
}
function cable(parent, mat, r, points) {
  const curve = new T.CatmullRomCurve3(points.map(p => new T.Vector3(...p)));
  return mesh(parent, new T.TubeGeometry(curve, 40,r,10), mat, 0,0,0);
}
function decal(parent, text, x,y,z, w,h, bg, fg) {
  const canvas = document.createElement('canvas');
  canvas.width = 768;
  canvas.height = Math.round(canvas.width*h/w);
  const ctx = canvas.getContext('2d');
  if (bg) {
    ctx.fillStyle = bg;
    ctx.fillRect(0,0,canvas.width,canvas.height);
  }
  ctx.fillStyle = fg;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.font = 'bold ' + canvas.height*.8 + 'px Arial';
  ctx.fillText(text,384,canvas.height*.47,740);
  const map = new T.CanvasTexture(canvas);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 8;
  const label = mesh(parent, new T.PlaneGeometry(w,h),
    new T.MeshBasicMaterial({ map, transparent: true, toneMapped: false }), x,y,z);
  label.rotation.x = pi/2;
  label.castShadow = false;
  return label;
}

export async function buildArm(scene) {
  const loader = new GLTFLoader();
  const links = await Promise.all(['base_link', ...joints.map((_,i) => 'link_'+(i+1))].map(async name => {
    const { scene } = await loader.loadAsync('../assets/kr210l150/'+name+'.glb');
    scene.traverse(obj => {
      if (obj.isMesh) obj.castShadow = obj.receiveShadow = true;
    });
    return scene;
  }));
  scene.add(links[0]);
  let parent = scene;
  const axes = joints.map(([xyz],i) => {
    parent = frame(parent,...xyz);
    parent.add(links[i+1]);
    return parent;
  });
  const tool = frame(parent,...flangeOffset);
  tool.rotation.y = -pi/2;
  cylinder(tool, silver,0,0,-.01,.098,.02);
  cylinder(tool, trim,0,0,-.037,.088,.034);
  // Metering valve, pneumatic lines and replaceable dispensing tip.
  cylinder(tool, steel,0,0,-.116,.065,.115);
  box(tool, trim,.011,0,-.18,.158,.14,.097,.012);
  box(tool, blue,.011,-.071,-.18,.11,.012,.051);
  cylinder(tool, silver,0,0,-.276,.054,.132);
  for (const z of [-.242,-.31,-.337]) cylinder(tool,trim,0,0,z,.059,.013);
  cylinder(tool, steel,0,0,-.355,.027,.028,'z',.044,6);
  cylinder(tool, silver,0,0,-.383,.016,.028,'z',.021);
  cylinder(tool, silver,0,0,-.4385,.002,.083,'z',.011);
  for (const y of [-.035,.035]) {
    cylinder(tool,gold,.102,y,-.183,.022,.041,'x');
    cable(tool, y < 0 ? blue : rubber,.013,[[.12,y,-.183],[.19,y,-.15],[.179,y,.057],[.1,y,.124]]);
  }
  // A flexible adhesive line runs from a guide on link 3 to the valve.
  const forearm = axes[2];
  const supply = mesh(forearm,new T.BufferGeometry(),rubber,0,0,0);
  for (const x of [.31,.83]) box(forearm,trim,x,.184,.114,.052,.108,.135,.015);
  const end = frame(tool,0,0,-toolLength);
  return (q,gap) => {
    end.position.z = -toolLength-gap;
    axes.forEach((axis,i) => axis.rotation[joints[i][1]] = q[i]);
    const inlet = forearm.worldToLocal(tool.localToWorld(new T.Vector3(.11,0,.116)));
    const route = [[-.15,.21,.11],[.02,.21,.25],[.31,.184,.173],[.83,.184,.173],
      [1.27,.184,.223],[1.61,.184,.15]].map(p => new T.Vector3(...p));
    route.push(inlet);
    supply.geometry.dispose();
    supply.geometry = new T.TubeGeometry(new T.CatmullRomCurve3(route),36,.032,10);
    return end.getWorldPosition(new T.Vector3());
  };
}

export async function buildFixture(scene) {
  const loader = new GLTFLoader();
  const [pane,housing] = await Promise.all(['yaris','gearbox'].map(async name => {
    const glb = await loader.loadAsync('../assets/workpieces/'+name+'.glb');
    return name === 'gearbox' ? glb.scene : glb.scene.getObjectByProperty('isMesh',true);
  }));
  const table = frame(scene, origin.x,origin.y,origin.z);
  for (const x of [-.852,.852]) for (const y of [-.51,.51]) {
    cylinder(table,trim,x,y,-.85,.088,.06);
    cylinder(table,silver,x,y,-.78,.036,.106);
    box(table,steel,x,y,-.463,.135,.136,.57,.012);
    box(table,trim,x,y,-.72,.145,.146,.063);
    box(table,trim,x,y,-.218,.169,.166,.096);
    box(table,silver,x,y,-.17,.211,.206,.023);
  }
  for (const x of [-.852,.852]) box(table,steel,x,0,-.616,.091,1.02,.092);
  for (const y of [-.51,.51]) {
    box(table,steel,0,y,-.616,1.7,.091,.092);
    box(table,trim,0,y,-.202,1.74,.125,.083);
  }
  box(table,trim,0,0,-.119,2.08,1.38,.098,.017);
  box(table,steel,0,0,-.08,2.084,1.384,.021);
  decal(table,'BONDING   /   STATION    01',-.37,-.691,-.131,.654,.066,'#e3e7ec','#21272c');
  for (let j=0; j<7; j++)
    box(table,j%2 ? trim : gold,.649+j*.043,-.691,-.133,.043,.004,.057,0).rotation.y = -.38;
  for (const [x,y,z,w,d] of [[0,0,0,1.7,1.65],[origin.x,origin.y,0,3.5,2.36]]) {
    const stamp = document.createElement('canvas');
    stamp.width = stamp.height = 128;
    const ctx = stamp.getContext('2d');
    const gradient = ctx.createRadialGradient(64,64,0,64,64,64);
    gradient.addColorStop(0,'#0a1322aa');
    gradient.addColorStop(1,'#0a132200');
    ctx.fillStyle = gradient;
    ctx.fillRect(0,0,128,128);
    const shadow = mesh(scene,new T.PlaneGeometry(w,d),new T.MeshBasicMaterial({
      map:new T.CanvasTexture(stamp), transparent:true, depthWrite:false }),x,y,z+.002);
    shadow.castShadow = false;
  }
  const fixtures = {};
  for (const [part, { height }] of Object.entries(parts)) {
    const group = frame(scene,origin.x,origin.y,height);
    fixtures[part] = group;
    group.visible = false;
    if (part === 'glass') windshield(group,pane);
    else gearbox(group,housing);
  }
  return part => {
    for (const [key,obj] of Object.entries(fixtures)) obj.visible = part === key;
  };
}

function windshield(group,pane) {
  // Vacuum cups sit below the concave glass on adjustable pedestals.
  for (const x of [-.39,.39]) for (const y of [-.24,.24]) {
    const { z,normal } = glassSurface(x,y);
    const bottom = origin.z-.07-parts.glass.height;
    cylinder(group,trim,x,y,bottom+.015,.115,.03);
    cylinder(group,steel,x,y,(z+bottom-.074)/2,.052,z-bottom-.074);
    cylinder(group,silver,x,y,z-.093,.035,.099);
    const cup = frame(group,x,y,z);
    cup.quaternion.setFromUnitVectors(new T.Vector3(0,0,1),new T.Vector3(...normal));
    cylinder(cup,blue,0,0,-.05,.042,.035);
    cylinder(cup,rubber,0,0,-.02,.042,.036,'z',.082);
  }

  // Planar UVs on the original FE triangles. The border and dot fade are
  // illustrative finishes, following the actual edge of the Yaris glass.
  const tex = document.createElement('canvas');
  tex.width = 1400;
  tex.height = 960;
  const ctx = tex.getContext('2d');
  const grad = ctx.createLinearGradient(0,0,1400,890);
  for (const [stop,color] of [[0,'#44818ecc'],[.28,'#70afc1aa'],[.29,'#acd7e3bb'],
    [.46,'#92c0ccbb'],[.47,'#5995a6aa'],[1,'#40778ccc']]) grad.addColorStop(stop,color);
  ctx.fillStyle = grad;
  ctx.fillRect(0,0,1400,960);
  ctx.translate(700,480);
  ctx.scale(1,-1);
  ctx.lineJoin = ctx.lineCap = 'round';
  ctx.strokeStyle = '#111a24';
  ctx.beginPath();
  for (const [x,y] of glass.edge) ctx.lineTo(x*1000,y*1000);
  ctx.closePath();
  ctx.lineWidth = 122;
  ctx.stroke();
  ctx.setLineDash([1,9]);
  for (const d of [0,1,2]) {
    ctx.lineWidth = 6-d*1.6;
    ctx.beginPath();
    for (const [x,y] of glass.inset) ctx.lineTo(x*(968-d*12),y*(955-d*18));
    ctx.stroke();
  }
  const map = new T.CanvasTexture(tex);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 8;
  map.flipY = true;
  const geo = pane.geometry, pos = geo.attributes.position;
  const uv = [];
  for (let i=0; i<pos.count; i++) uv.push(.5+pos.getX(i)/1.4,.5+pos.getY(i)/.96);
  geo.setAttribute('uv',new T.Float32BufferAttribute(uv,2));
  pane.material = new T.MeshPhysicalMaterial({ map, transparent:true, side:T.DoubleSide, roughness:.44,
    metalness:.25, clearcoat:.10, clearcoatRoughness:.34, envMapIntensity:.36 });
  group.add(pane);
  const edge = glass.edge.slice(0,-1).map(([x,y]) => new T.Vector3(x,y,glassSurface(x,y).z));
  mesh(group,new T.TubeGeometry(new T.CatmullRomCurve3(edge,true),450,.003,8,true),trim,0,0,0);
}

function gearbox(group,housing) {
  housing.traverse(obj => {
    if (obj.isMesh) obj.castShadow = obj.receiveShadow = true;
  });
  group.add(housing);

  // The pallet locates on the table and holds the casting by its lower feet.
  const base = origin.z-.0695-parts.gearbox.height;
  for (let j=-5; j<=5; j++)
    box(group,steel,0,.047*j,base+.011,.81,.045,.022,.002);
  box(group,trim,0,0,-.11775,.697,.445,.0255,.005);
  for (const side of [-1,1]) {
    for (const [x,y] of [[-.113,.146],[.16,.109]]) {
      const clamp = frame(group,x,side*y,-.105);
      clamp.rotation.z = side===1 ? 0 : pi;
      cylinder(clamp,silver,0,0,.008,.0055,.016);
      box(clamp,steel,0,.043,.019,.036,.051,.038,.003);
      box(clamp,trim,0,.031,.042,.023,.077,.014,.002).rotation.x = .34;
      cylinder(clamp,silver,0,0,.023,.008,.014);
      cylinder(clamp,silver,0,.038,.051,.006,.051);
      cylinder(clamp,trim,0,.038,.069,.012,.012,'z',.012,6);
      box(clamp,trim,0,.063,.080,.012,.064,.012,.004).rotation.x = .23;
    }
    for (const x of [-.318,.318]) {
      cylinder(group,rubber,x,.19*side,-.105,.014,.002);
      cylinder(group,silver,x,.19*side,-.102,.009,.005,'z',.009,6);
    }
  }
}

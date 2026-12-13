// Run against the checked-in WASM, without a browser or Three.js.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import createVegam from '../wasm/vegam/vegam.js';
import { buildChain, joints } from '../adhesive-dispensing/kuka.js';
import { parts, table, normalAt, glassSurface } from '../adhesive-dispensing/parts.js';
import { interpolate, jointsAt, pattern, plan } from '../adhesive-dispensing/planner.js';

// Check the actual exported GLBs independently of the planner's height
// model. Isolate the machined face from the gears and the lower casting.
function meshHeight(file) {
  const bytes = readFileSync(new URL('../assets/workpieces/'+file+'.glb',import.meta.url));
  const end = 20+bytes.readUInt32LE(12);
  const gltf = JSON.parse(bytes.toString('utf8',20,end));
  if (file === 'gearbox') {
    const bounds = gltf.meshes.map(m => gltf.accessors[m.primitives[0].attributes.POSITION]);
    const size = [0,1,2].map(k => Math.round(1000 * (
      Math.max(...bounds.map(b => b.max[k])) - Math.min(...bounds.map(b => b.min[k]))
    )));
    assert.deepEqual(size,[558,326,201],'gearbox size in mm');
  }
  const mesh = file === 'gearbox' ? gltf.meshes.find(m => m.name === 'Flange') : gltf.meshes[0];
  const primitive = mesh.primitives[0];
  function values(index,Type,stride) {
    const a = gltf.accessors[index], view = gltf.bufferViews[a.bufferView];
    const offset = bytes.byteOffset+end+8+(view.byteOffset || 0)+(a.byteOffset || 0);
    return new Type(bytes.buffer,offset,stride*a.count);
  }
  const v = values(primitive.attributes.POSITION,Float32Array,3);
  const f = values(primitive.indices,Uint32Array,1);
  const faces = [];
  for (let i=0; i<f.length; i+=3) {
    const a = 3*f[i], b = 3*f[i+1], c = 3*f[i+2];
    if (file === 'gearbox' && Math.min(v[a+2],v[b+2],v[c+2]) < -.0001) continue;
    faces.push([a,b,c]);
  }
  return (x,y) => {
    for (const [a,b,c] of faces) {
      const dx=x-v[a], dy=y-v[a+1];
      const ux=v[b]-v[a], uy=v[b+1]-v[a+1], vx=v[c]-v[a], vy=v[c+1]-v[a+1];
      const det=ux*vy-uy*vx;
      const u=(dx*vy-dy*vx)/det, w=(dy*ux-dx*uy)/det;
      if (u>=0 && w>=0 && u+w<=1) return v[a+2]*(1-u-w)+v[b+2]*u+v[c+2]*w;
    }
    return NaN;
  };
}
const heights = { glass:meshHeight('yaris'), gearbox:meshHeight('gearbox') };

const vegam = await createVegam();
const chain = buildChain(vegam);
const sketch = [[-.73,-.3],[-.51,.38],[0,-.19],[.53,.37],[.72,-.34]];
assert.throws(() => pattern('glass','custom',[[0,0],[.01,0]]),/longer/);

function check(part,name,target) {
  const {gap} = parts[part];
  const points = pattern(part,name,sketch);
  if (part === 'gearbox') assert.deepEqual(points[0].xyz,points.at(-1).xyz);
  const { tool, joint } = plan(vegam,points,target);
  for (let i=1; i<tool.x.length-1; i+=part === 'glass' ? 15 : 1) {
    const x=tool.x[i]-table.x, y=tool.y[i]-table.y;
    if (part === 'glass') {
      const z=heights.glass(x,y);
      assert.ok(Math.abs(z+parts.glass.height-tool.z[i]) < .0008,'stroke left the Yaris mesh');
    } else {
      const dx=tool.x[i+1]-tool.x[i-1], dy=tool.y[i+1]-tool.y[i-1];
      const ds=Math.hypot(dx,dy);
      for (const offset of [-.002,0,.002]) {
        const z=heights.gearbox(x-dy*offset/ds,y+dx*offset/ds);
        assert.ok(Math.abs(z)<.001, 'stroke left the machined flange at '+[x,y,offset,z]);
      }
    }
  }
  assert.equal(tool.duration,joint.duration);
  assert.ok(Math.abs(tool.length-joint.length) < .001);
  assert.ok(Math.max(...tool.speed) <= target*1.002);
  assert.ok(tool.uniformity > joint.uniformity);
  if (part === 'glass') assert.ok(Math.max(...tool.tilt)-Math.min(...tool.tilt) > 5);
  for (const run of [tool,joint]) {
    assert.ok(run.ratio.every(v => Number.isFinite(v) && v>0));
    const volume = run.ratio.reduce((a,b) => a+b)*run.length/run.ratio.length;
    assert.ok(Math.abs(volume-target*run.duration)<1e-7);
    assert.ok(run.q.every((value,i) => {
      const [,,lo,hi] = joints[i%6];
      return value >= lo*Math.PI/180 && value <= hi*Math.PI/180;
    }));
    // Sample between knots, including both ends and the time-scaled baseline.
    for (let i=0;i<=300;i++) {
      const t = run.duration*(i/300);
      const pose = chain.pose(jointsAt(run,t));
      const [x,y,z] = [run.x,run.y,run.z].map(v => interpolate(run.t,v,t));
      const dx = x-table.x, dy = y-table.y;
      const h = part === 'glass' ? glassSurface(dx,dy).z : 0;
      assert.ok(Math.abs(z-parts[part].height-h) < .0005,'contact point left surface');
      const n = normalAt(part,dx,dy);
      for (let k=0;k<3;k++) {
        assert.ok(Math.abs(pose[k]+n[k])<.001,'nozzle tilted away from normal');
        assert.ok(Math.abs(pose[12+k]+gap*pose[k]-[x,y,z][k]) < .0001,'bead detached from nozzle');
      }
      const f = interpolate(run.t,run.s,t)/run.length;
      for (const axis of ['x','y','z']) {
        const a = interpolate(tool.s,tool[axis],tool.length*f);
        const b = interpolate(joint.s,joint[axis],joint.length*f);
        assert.ok(Math.abs(a-b)<.0005,'mode switch moved the nozzle');
      }
    }
  }
  console.log(part,name,target,tool.duration.toFixed(2)+'s',tool.uniformity.toFixed(3),joint.uniformity.toFixed(3));
}

for (const [part, { patterns }] of Object.entries(parts)) {
  for (const name of Object.keys(patterns)) check(part,name,part === 'gearbox' ? .10 : .30);
  if (part !== 'gearbox') check(part,'custom',.30);
}
check('glass','perimeter',.15);
check('glass','inset',.45);
check('gearbox','inner',.15);
check('gearbox','perimeter',.05);
chain.delete();

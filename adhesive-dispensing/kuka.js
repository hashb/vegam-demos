// ROS-Industrial kuka_kr210_support, kr210l150_macro.xacro. See assets/kr210l150.
// Joint origin in metres, local axis, lower/upper travel and max speed in degrees.
export const joints = [
  [[-.00262,.00097586,.33099], 'z', -185,185,123],
  [[.35277,-.037476,.4192], 'y', -45,85,115],
  [[-.000098483,-.1475,1.2499], 'y', -210,65,112],
  [[.95795,.184,-.055059], 'x', -350,350,179],
  [[.542,0,0], 'y', -125,125,172],
  [[.1925,0,0], 'x', -350,350,219],
];
export const flangeOffset = [.0375,0,-.00023924];
export const toolLength = .48;
const rad = Math.PI/180;

export function buildChain(vegam) {
  const chain = new vegam.SerialChain();
  for (const [origin, axis] of joints)
    chain.addRevolute(origin, [0,0,0], ['x','y','z'].map(a => +(a === axis)));
  chain.addFixed(flangeOffset, [0,0,0]);
  chain.addFixed([toolLength,0,0], [0,0,0]);
  return chain;
}

// Local +X is the dispensing axis. Choose roll to keep local +Y aligned
// with the projection of the table's Y direction onto the tangent plane.
export function inverse({ xyz, normal, gap }) {
  const [o,s,a,b,c,d] = joints.map(j => j[0]);
  const X = normal.map(n => -n);
  const h = Math.hypot(X[2],X[0]);
  const Z = [-X[2]/h,0,X[0]/h];
  const Y = [-Z[2]*X[1],h,Z[0]*X[1]];
  const reach = gap + toolLength + flangeOffset[0] + d[0];
  const [x,y,z] = xyz.map((p,i) => p-o[i]-reach*X[i]-flangeOffset[2]*Z[i]);

  // Solve to the wrist centre, accounting for the lateral offsets in the URDF.
  const lateral = s[1]+a[1]+b[1];
  const yaw = Math.atan2(y,x)-Math.asin(lateral/Math.hypot(x,y));
  const r = Math.sqrt(x*x+y*y-lateral*lateral)-s[0];
  const dz = z-s[2];
  const upper = Math.hypot(a[0],a[2]), fore = Math.hypot(b[0]+c[0],b[2]);
  const bend = Math.acos((r*r+dz*dz-upper*upper-fore*fore)/(2*upper*fore));
  const elevation = Math.atan2(dz,r)+Math.atan2(fore*Math.sin(bend),upper+fore*Math.cos(bend));
  const shoulder = Math.atan2(a[2],a[0])-elevation;
  const pitch = Math.atan2(b[2],b[0]+c[0])-elevation+bend;

  // Decompose the remaining orientation as Rx(A4) Ry(A5) Rx(A6).
  const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
  const row0 = v => cp*(cy*v[0]+sy*v[1])-sp*v[2];
  const q = [yaw, shoulder, pitch-shoulder,
    Math.atan2(cy*X[1]-sy*X[0], -sp*(cy*X[0]+sy*X[1])-cp*X[2]),
    Math.acos(row0(X)), Math.atan2(row0(Y),row0(Z))];
  if (q.some((v,i) => !Number.isFinite(v) || v < joints[i][2]*rad || v > joints[i][3]*rad))
    throw Error('This path exceeds the KR 210 L150 joint range.');
  return q;
}

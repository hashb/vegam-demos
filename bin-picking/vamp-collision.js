// VAMP's UR5 validator uses the same cell frame as kinematics.js.
export function createVampCollision(vamp, boxes) {
  const env = new vamp.Environment();
  for (const { c, h } of boxes) env.add_cuboid(...c, 0, 0, 0, ...h);

  function vec(values) {
    const vector = new vamp.VectorFloat();
    for (const value of values) vector.push_back(value);
    return vector;
  }

  function valid(q) {
    const vector = vec(q);
    try {
      return vamp.validate(vector, env);
    } finally {
      vector.delete();
    }
  }

  return { env, vec, valid };
}

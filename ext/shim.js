// Appended to vegam.js (emcc --post-js): JavaScript signatures for the
// extension in module.cpp. Embind cannot add methods to a class registered
// elsewhere or take optional arguments, so the extension registers free
// functions and underscored methods, and this adds the methods users call:
//
//   const model = vegam.RobotModel.fromChain(UR5.chain);
//   model.setPayload(8, [0, 0, 0.1]);
//   limits.jointTorque(model, [150, 150, 150, 28, 28, 28]);
//
// It runs inside the module factory, before createVegam() returns: right
// away when the runtime is already up (current Emscripten runs it before the
// post-js code), otherwise after it starts.
const installVegamExt = () => {
  const M = Module;
  const opt = (v) => (v === undefined ? null : v);

  const R = M.RobotModel.prototype;
  // URDF joint origin (xyz, rpy), axis, and the <inertial> of the child link:
  // { mass, xyz, rpy, inertia: [ixx, ixy, ixz, iyy, iyz, izz] }.
  R.addFixed = function (xyz, rpy, inertial) {
    this._addJoint(0, opt(xyz), opt(rpy), null, opt(inertial));
    return this;
  };
  R.addRevolute = function (xyz, rpy, axis, inertial) {
    this._addJoint(1, opt(xyz), opt(rpy), axis, opt(inertial));
    return this;
  };
  R.addPrismatic = function (xyz, rpy, axis, inertial) {
    this._addJoint(2, opt(xyz), opt(rpy), axis, opt(inertial));
    return this;
  };
  // Payload on the tool frame: mass, centre of mass (tool frame) and inertia
  // about the centre of mass (6 values ixx ixy ixz iyy iyz izz, or 3 for a
  // diagonal; a point mass if omitted).
  R.setPayload = function (mass, com, inertia) {
    this._setPayload(mass, opt(com), opt(inertia));
    return this;
  };
  // Joint torques J^T F for a tool-frame force (3) and optional moment (3),
  // optionally scaled per sample by `engagement`.
  R.wrenchTorque = function (q, force, moment, engagement) {
    return this._wrenchTorque(q, opt(force), opt(moment), opt(engagement));
  };
  // From an array of joints { type, xyz, rpy, axis, inertial }; `type` is
  // 'fixed', 'revolute' or 'prismatic' (default: revolute with an axis, fixed without).
  M.RobotModel.fromChain = function (chain) {
    const model = new M.RobotModel();
    for (const j of chain) {
      const type = j.type || (j.axis ? 'revolute' : 'fixed');
      const code = { fixed: 0, revolute: 1, prismatic: 2 }[type];
      if (code === undefined) throw new Error(`unknown joint type ${type}`);
      model._addJoint(code, opt(j.xyz), opt(j.rpy), code ? j.axis : null, opt(j.inertial));
    }
    return model;
  };

  M.CutterCompliance.prototype.states = function (q, qd, engagement) {
    return this._states(q, qd, opt(engagement));
  };

  // path.smooth(tolerance, samples): smooth on the given path positions
  // (vegam's own path.smooth(tolerance) chooses uniform samples).
  const smooth = M.Path.prototype.smooth;
  M.Path.prototype.smooth = function (tolerance, samples) {
    return samples === undefined ? smooth.call(this, tolerance) : M.ext_smoothPath(this, tolerance, samples);
  };

  const C = M.Constraints.prototype;
  // Joint torque limits with RNEA inverse dynamics of `model` (copied, with
  // its current payload). `limit`: one value per joint (symmetric) or
  // [lower, upper]. Friction is not modeled: leave headroom for it in `limit`.
  // `scale`: { s, v }, a piecewise-linear factor on the limits along the path.
  C.jointTorque = function (model, limit, scale) {
    M.ext_jointTorque(this, model, limit, opt(scale));
  };
  // Limits on d(tau)/dt (third order, selects TOPPRA3).
  C.jointTorqueRate = function (model, limit, scale) {
    M.ext_jointTorqueRate(this, model, limit, opt(scale));
  };
  // Cup pull and shear limits of a vacuum gripper holding the payload of a
  // model: grip = new vegam.SuctionGrip(model, { cups: [[x, y], ...], pull, shear }).
  C.suctionGrip = function (grip, scale) {
    M.ext_suctionGrip(this, grip, opt(scale));
  };
  // Per-axis limits on the motion of the model's tool frame origin, in the
  // tool frame's own axes (R^T v, R^T a, R^T j). `limit`: a number or one
  // value per selected axis. `options`: { axes } (0 x, 1 y, 2 z; default
  // all). `scale`: { s, v } along the path. Jerk is third order (TOPPRA3).
  C.toolFrameVelocity = function (model, limit, options, scale) {
    M.ext_toolFrameVelocity(this, model, limit, opt(options), opt(scale));
  };
  C.toolFrameAcceleration = function (model, limit, options, scale) {
    M.ext_toolFrameAcceleration(this, model, limit, opt(options), opt(scale));
  };
  // Angular components in the tool frame, in rad/s and rad/s².
  C.toolAngularVelocity = function (model, limit, options, scale) {
    M.ext_toolAngularVelocity(this, model, limit, opt(options), opt(scale));
  };
  C.toolAngularAcceleration = function (model, limit, options, scale) {
    M.ext_toolAngularAcceleration(this, model, limit, opt(options), opt(scale));
  };
  C.toolFrameJerk = function (model, limit, options, scale) {
    M.ext_toolFrameJerk(this, model, limit, opt(options), opt(scale));
  };
  // Pixel speed limit [px/s] on world points seen by a camera on the model's
  // tool frame: camera = new vegam.Camera(model, { fx, fy, cx, cy }),
  // `points`: [[x, y, z], ...]. `scale`: { s, v } along the path.
  C.imageVelocity = function (camera, points, limit, scale) {
    M.ext_imageVelocity(this, camera, points, limit, opt(scale));
  };
  // A tray whose local +Z is the upward normal. Scale 1 keeps full contact
  // and friction limits. Larger values relax the cone while the tray is empty.
  C.trayFriction = function (model, mu, scale) {
    M.ext_trayFriction(this, model, mu, opt(scale));
  };
  // `engagement`: { s, v }, a contact fraction along the path (0 in air).
  C.toolDeflection = function (cutter, tolerance, engagement) {
    M.ext_toolDeflection(this, cutter, tolerance, opt(engagement));
  };
  C.cuttingTorque = function (cutter, limit, engagement) {
    M.ext_cuttingTorque(this, cutter, limit, opt(engagement));
  };
  // Joint torque limits with an external tool-frame process wrench
  // `{ force: [fx, fy, fz], moment?: [mx, my, mz] }` scaled along the path by
  // `engagement` ({ s, v }, 0 in air).
  C.processTorque = function (model, limit, wrench, engagement) {
    const f = Array.isArray(wrench) ? wrench : wrench?.force;
    const m = Array.isArray(wrench) ? null : wrench?.moment;
    M.ext_processTorque(this, model, limit, opt(f), opt(m), opt(engagement));
  };
};
if (Module.RobotModel) installVegamExt();
else addOnPostRun(installVegamExt);

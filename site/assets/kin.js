// Kinematics of the 4-DOF arm, ported from simulation/ros/src/my_robot_gazebo/scripts/
// (forward_kinematics.py, kinematics.py) and the paper's Eq. 7. Lengths in metres, angles in radians.
(function (root) {
  "use strict";
  var L1 = 0.04355, L2 = 0.140, L3 = 0.133, L4 = 0.109;

  // Joint positions in the arm plane: r is horizontal reach along azimuth q1, z is height.
  function chain(q) {
    var q2 = q[1], d = q[1] - q[2], s = d + q[3];
    var p0 = [0, 0], p1 = [0, L1];
    var p2 = [p1[0] - L2 * Math.sin(q2), p1[1] + L2 * Math.cos(q2)];
    var p3 = [p2[0] - L3 * Math.sin(d), p2[1] + L3 * Math.cos(d)];
    var p4 = [p3[0] - L4 * Math.sin(s), p3[1] + L4 * Math.cos(s)];
    return [p0, p1, p2, p3, p4];
  }

  // F(q) = [-c1 R, -s1 R, d1 + l2 c2 + l3 c_delta + l4 c_sigma]
  function fk(q) {
    var d = q[1] - q[2], s = d + q[3];
    var R = L2 * Math.sin(q[1]) + L3 * Math.sin(d) + L4 * Math.sin(s);
    var z = L1 + L2 * Math.cos(q[1]) + L3 * Math.cos(d) + L4 * Math.cos(s);
    return [-Math.cos(q[0]) * R, -Math.sin(q[0]) * R, z];
  }

  // Analytical 3x4 linear Jacobian (paper Eq. 7)
  function jac(q) {
    var s1 = Math.sin(q[0]), c1 = Math.cos(q[0]);
    var d = q[1] - q[2], s = d + q[3];
    var R = L2 * Math.sin(q[1]) + L3 * Math.sin(d) + L4 * Math.sin(s);
    var C = L2 * Math.cos(q[1]) + L3 * Math.cos(d) + L4 * Math.cos(s);
    var Rp = L3 * Math.sin(d) + L4 * Math.sin(s);
    var Cp = L3 * Math.cos(d) + L4 * Math.cos(s);
    return [
      [s1 * R, -c1 * C, c1 * Cp, -L4 * Math.cos(s) * c1],
      [-c1 * R, -s1 * C, s1 * Cp, -L4 * Math.cos(s) * s1],
      [0, -R, Rp, -L4 * Math.sin(s)]
    ];
  }

  function inv3(m) {
    var a = m[0][0], b = m[0][1], c = m[0][2], d = m[1][0], e = m[1][1], f = m[1][2], g = m[2][0], h = m[2][1], k = m[2][2];
    var A = e * k - f * h, B = -(d * k - f * g), Cc = d * h - e * g;
    var det = a * A + b * B + c * Cc;
    if (!isFinite(det) || det === 0) throw new Error("singular 3x3 in DLS step");
    return [
      [A / det, -(b * k - c * h) / det, (b * f - c * e) / det],
      [B / det, (a * k - c * g) / det, -(a * f - c * d) / det],
      [Cc / det, -(a * h - b * g) / det, (a * e - b * d) / det]
    ];
  }

  function wrap(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

  // Newton-Raphson with damped least squares, as kinematics.inverse_kinematics_func:
  // step 0.5, lambda 0.01, tolerance 1e-4 m, 500 iterations, joints clamped to [-1.57, 1.57].
  function ik(q0, target, opts) {
    opts = opts || {};
    var lam = opts.damping === undefined ? 0.01 : opts.damping;
    var tol = opts.tolerance || 1e-4, maxIter = opts.maxIter || 500, alpha = 0.5, lim = 1.57;
    var q = q0.map(wrap), err = Infinity, i;
    for (i = 0; i < maxIter; i++) {
      var x = fk(q), e = [target[0] - x[0], target[1] - x[1], target[2] - x[2]];
      err = Math.hypot(e[0], e[1], e[2]);
      if (err < tol) return { q: q, err: err, iter: i, converged: true };
      var J = jac(q), JJt = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], r, c, k;
      for (r = 0; r < 3; r++) for (c = 0; c < 3; c++) {
        var sum = 0;
        for (k = 0; k < 4; k++) sum += J[r][k] * J[c][k];
        JJt[r][c] = sum + (r === c ? lam * lam : 0);
      }
      var M = inv3(JJt), w = [0, 0, 0];
      for (r = 0; r < 3; r++) w[r] = M[r][0] * e[0] + M[r][1] * e[1] + M[r][2] * e[2];
      for (k = 0; k < 4; k++) {
        var dq = J[0][k] * w[0] + J[1][k] * w[1] + J[2][k] * w[2];
        q[k] = Math.max(-lim, Math.min(lim, wrap(q[k] + alpha * dq)));
      }
    }
    return { q: q, err: err, iter: i, converged: false };
  }

  root.Kin = { L1: L1, L2: L2, L3: L3, L4: L4, chain: chain, fk: fk, jac: jac, ik: ik };
})(typeof window !== "undefined" ? window : globalThis);

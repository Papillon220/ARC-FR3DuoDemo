/* MobileFR3DuoSim – Trajektorien: libfranka-MotionGenerator (Port), Polynom 5. Ordnung, kartesische Geraden */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const T = (FD.traj = {});

  /**
   * Gelenkraum-PTP wie MotionGenerator in franka_matlab_robot_utils.cpp (MATLAB-Toolbox):
   * synchronisiertes Profil mit kubischem Anfahren/Abbremsen, alle Gelenke erreichen das Ziel gleichzeitig.
   * Gibt { duration, at(t) → q } zurück.
   */
  T.motionGenerator = function (qStart, qGoal, speedFactor) {
    const sf = FD.clamp(speedFactor || 0.5, 0.01, 1);
    const n = qStart.length;
    const dqMax = C.mg.dq.map((v) => v * sf),
      ddqS = C.mg.ddq.map((v) => v * sf),
      ddqG = C.mg.ddq.map((v) => v * sf);
    const dq = qGoal.map((g, i) => g - qStart[i]);
    const sign = dq.map(Math.sign);
    const EPS = 1e-6; // kDeltaQMotionFinished
    const tf = new Array(n).fill(0);
    for (let i = 0; i < n; i++) {
      if (Math.abs(dq[i]) <= EPS) continue;
      let vr = dqMax[i];
      if (Math.abs(dq[i]) < 0.75 * (vr * vr) / ddqS[i] + 0.75 * (vr * vr) / ddqG[i]) vr = Math.sqrt(((4 / 3) * dq[i] * sign[i] * (ddqS[i] * ddqG[i])) / (ddqS[i] + ddqG[i]));
      const t1 = (1.5 * vr) / ddqS[i],
        dt2 = (1.5 * vr) / ddqG[i];
      tf[i] = t1 / 2 + dt2 / 2 + Math.abs(dq[i]) / vr;
    }
    const maxTf = Math.max(0, ...tf);
    const vs = new Array(n).fill(0),
      t1s = new Array(n).fill(0),
      t2s = new Array(n).fill(0),
      tfs = new Array(n).fill(0),
      q1 = new Array(n).fill(0);
    for (let i = 0; i < n; i++) {
      if (Math.abs(dq[i]) <= EPS) continue;
      const a = 0.75 * (ddqG[i] + ddqS[i]),
        b = -maxTf * ddqG[i] * ddqS[i],
        c = Math.abs(dq[i]) * ddqG[i] * ddqS[i];
      const disc = Math.max(0, b * b - 4 * a * c);
      vs[i] = (-b - Math.sqrt(disc)) / (2 * a);
      t1s[i] = (1.5 * vs[i]) / ddqS[i];
      const dt2s = (1.5 * vs[i]) / ddqG[i];
      tfs[i] = t1s[i] / 2 + dt2s / 2 + Math.abs(dq[i] / vs[i]);
      t2s[i] = tfs[i] - dt2s;
      q1[i] = vs[i] * sign[i] * 0.5 * t1s[i];
    }
    function at(t) {
      const q = new Array(n);
      for (let i = 0; i < n; i++) {
        let d;
        if (Math.abs(dq[i]) <= EPS) d = 0;
        else if (t < t1s[i]) d = (-1 / Math.pow(t1s[i], 3)) * vs[i] * sign[i] * (0.5 * t - t1s[i]) * Math.pow(t, 3);
        else if (t < t2s[i]) d = q1[i] + (t - t1s[i]) * vs[i] * sign[i];
        else if (t < tfs[i]) {
          const td = t2s[i] - t1s[i],
            dt2s = tfs[i] - t2s[i];
          d = dq[i] + 0.5 * ((1 / Math.pow(dt2s, 3)) * (t - t1s[i] - 2 * dt2s - td) * Math.pow(t - t1s[i] - td, 3) + (2 * t - 2 * t1s[i] - dt2s - 2 * td)) * vs[i] * sign[i];
        } else d = dq[i];
        q[i] = qStart[i] + d;
      }
      return q;
    }
    return { duration: maxTf, at };
  };

  /** Polynom 5. Ordnung (Ruck-begrenzt): s(τ) mit s, ṡ, s̈ = 0 an den Rändern */
  T.quintic = (tau) => {
    tau = FD.clamp(tau, 0, 1);
    return tau * tau * tau * (10 - 15 * tau + 6 * tau * tau);
  };

  /** Lineare Interpolation zweier Posen (Position linear, Orientierung über Drehvektor) */
  T.interpPose = function (A, B, s) {
    const M4 = FD.M4;
    const p = FD.V3.add(M4.pos(A), FD.V3.scale(FD.V3.sub(M4.pos(B), M4.pos(A)), s));
    const rv = FD.kin.rotErr(A, B); // Drehvektor von A nach B (Welt)
    const ang = FD.V3.norm(rv);
    let R = A;
    if (ang > 1e-9) {
      const k = FD.V3.scale(rv, 1 / ang),
        th = ang * s;
      const c = Math.cos(th),
        si = Math.sin(th),
        v = 1 - c;
      const Rk = FD.M4.I();
      Rk[0] = k[0] * k[0] * v + c;
      Rk[1] = k[0] * k[1] * v - k[2] * si;
      Rk[2] = k[0] * k[2] * v + k[1] * si;
      Rk[4] = k[1] * k[0] * v + k[2] * si;
      Rk[5] = k[1] * k[1] * v + c;
      Rk[6] = k[1] * k[2] * v - k[0] * si;
      Rk[8] = k[2] * k[0] * v - k[1] * si;
      Rk[9] = k[2] * k[1] * v + k[0] * si;
      Rk[10] = k[2] * k[2] * v + c;
      R = FD.M4.mul(Rk, A);
    }
    const out = new Float64Array(R);
    out[3] = p[0];
    out[7] = p[1];
    out[11] = p[2];
    return out;
  };
})();

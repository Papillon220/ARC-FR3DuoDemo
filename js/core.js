/* MobileFR3DuoSim – Grundfunktionen, Konfiguration, Hilfsfunktionen, Plot */
(function () {
  'use strict';
  const FD = (window.FD = window.FD || {});
  FD.VERSION = 'V1.7.2'; // Programmversion (Kopfzeile und Demo-Banner werden beim Start daraus gesetzt)
  // Datum der letzten Änderung: jüngster Zeitstempel von Seite, Skripten und Stylesheets (Server-Header „Last-Modified“);
  // ohne Webserver (file://) gilt das Änderungsdatum der HTML-Datei
  FD.showLastModified = function () {
    const set = (t) => document.querySelectorAll('.last-modified').forEach((el) => (el.textContent = new Date(t).toLocaleDateString('de-DE')));
    set(Date.parse(document.lastModified) || Date.now());
    if (!location.protocol.startsWith('http')) return;
    const urls = [location.href, ...[...document.scripts].map((s) => s.src), ...[...document.querySelectorAll('link[rel=stylesheet]')].map((l) => l.href)].filter(
      (u) => u && new URL(u).origin === location.origin
    );
    Promise.all(urls.map((u) => fetch(u, { method: 'HEAD', cache: 'no-store' }).then((r) => Date.parse(r.headers.get('Last-Modified')) || 0, () => 0))).then((ts) => {
      const t = Math.max(...ts);
      if (t) set(t);
    });
  };

  FD.D2R = Math.PI / 180;
  FD.R2D = 180 / Math.PI;
  FD.clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
  FD.wrapPi = (a) => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
  FD.lerp = (a, b, t) => a + (b - a) * t;
  /** Normalverteilte Zufallszahl (Box-Muller) */
  FD.randn = () => {
    let u = 0,
      v = 0;
    while (u === 0) u = Math.random();
    while (v === 0) v = Math.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  };

  // ------------------------------------------------------------------
  // Konfiguration – Werte aus „Prototype Manual and Datasheets Mobile FR3 Duo“ (R04245),
  // FR3-Parameter aus der Franka-Dokumentation (FCI / franka_description), MotionGenerator aus der MATLAB-Toolbox
  // Einheiten: m, rad, s (Anzeige teils in mm und °)
  // ------------------------------------------------------------------
  FD.config = {
    // Tactile Mobile Robot (TMR v0.2): Hülle 800 x 580 x 350 mm (Kollisionsnetz tmrv0_2.stl), holonom, 1,5 m/s, 125 kg, Nutzlast 130 kg
    // Fahrwerk nach franka_description (tmrv0_2.xacro): zwei lenkbare Antriebe (ARGO Drive, r = 50 mm) diagonal vorn rechts /
    // hinten links bei (±0,3 | ∓0,2) m, zwei Lenkrollen (r = 30 mm) an den anderen Ecken; der hintere Antrieb sitzt an einer Schwinge
    tmr: {
      L: 0.8,
      W: 0.58,
      H: 0.35,
      mass: 125,
      payload: 130,
      vmax: 1.5, // m/s (Datenblatt)
      wmax: 1.5, // rad/s (Annahme)
      amax: 1.0, // m/s² (Annahme)
      alphamax: 2.0, // rad/s² (Annahme)
      drives: [
        { name: 'Antrieb vorn', x: 0.3, y: -0.2 },
        { name: 'Antrieb hinten', x: -0.3, y: 0.2 },
      ],
      driveR: 0.05, // Radradius ARGO Drive
      casters: [
        [0.3, 0.2],
        [-0.3, -0.2],
      ],
      casterR: 0.03,
      battery: { V: 48, Ah: 44, socV: [[52.7, 100], [52.15, 70], [51.24, 33], [50.87, 25], [50.45, 15], [48.0, 0]] },
    },
    // Lidar: 2 x SICK nanoScan3 (vorne links, hinten rechts, kopfüber montiert), je 275° Öffnungswinkel; Lage aus tmrv0_2.xacro
    lidar: [
      { name: 'front-lidar', x: 0.3275, y: 0.2175, yaw: Math.PI / 4, z: 0.19065 },
      { name: 'rear-lidar', x: -0.3275, y: -0.2175, yaw: (-3 * Math.PI) / 4, z: 0.19065 },
    ],
    lidarFov: 275 * (Math.PI / 180),
    lidarRange: 30, // m (Lehrwert; nanoScan3: Schutzfeld bis 3 m, Messbereich 40 m)
    // Kameras (Montagepunkte aus tmrv0_2.xacro und fr3_duo_head.xacro): RealSense D455 an allen vier Seiten des TMR, ZED Mini am Kopf
    // x, y, z im TMR-KS, yaw = Blickrichtung; Kopfkamera relativ zum Montagekit (mount_link), um pitch nach unten geneigt
    cams: {
      front: { x: 0.380705, y: 0, z: 0.2345, yaw: 0 },
      rear: { x: -0.380705, y: 0, z: 0.2345, yaw: Math.PI },
      left: { x: 0, y: 0.272712, z: 0.1145, yaw: Math.PI / 2 },
      right: { x: 0, y: -0.272712, z: 0.1145, yaw: -Math.PI / 2 },
      head: { x: 0.0498, y: -0.02, z: 0.167 + 0.2345, pitch: 0.7156 },
    },
    // Franka Spine (franka_description): Säule ab TMR-Oberseite bei x = 138,289 mm, Schlitten (prismatisches Gelenk) 266,711 mm davor
    // und 100 mm über dem Säulenfuß, Hub 0 … 850 mm; Montagekit (mount_link) bei x = 405 mm, z = 450 mm + Hub.
    // j2Min = J2-Höhe bei Hub 0 (aus der Kette berechnet, siehe unten); v_max 0,3 m/s nach Datenblatt (URDF-Grenze: 0,1 m/s)
    spine: { x0: 0.138289, z0: 0.35, slideX: 0.266711, slideZ: 0.1, j2Min: 0.7064, stroke: 0.85, nominal: 0.6, vmax: 0.3, amax: 0.6, col: { x: 0.1513, w: 0.2725, d: 0.301, top: 1.461 } },
    // FR3 Duo Mount (fr3_duo_mount/kinematics.yaml): Lage der Arm-Basis (link0) relativ zum mount_link,
    // links xyz = (36,9 | 50,18 | 50,885) mm, RPY = (−0,89335, −0,17456, −0,46335) rad = (−51,185°, −10,002°, −26,548°); rechts gespiegelt.
    // Daraus folgt die Schulter J2 bei (525,5 | ±298,6) mm (vgl. Handbuch Abb. 7: 525 | ±299 mm)
    mount: { xyz: [0.0369, 0.05018, 0.050885], rpy: [-0.89334809, -0.17456074, -0.46334506], rpyL: [-51.18507533, -10.00159382, -26.54771649], j2x: 0.5255, j2y: 0.2986 },
    // Franka Research 3 – modifizierte DH-Parameter (Craig): T = Rx(α)·Tx(a)·Rz(θ)·Tz(d)
    dh: [
      { a: 0, d: 0.333, alpha: 0 },
      { a: 0, d: 0, alpha: -Math.PI / 2 },
      { a: 0, d: 0.316, alpha: Math.PI / 2 },
      { a: 0.0825, d: 0, alpha: Math.PI / 2 },
      { a: -0.0825, d: 0.384, alpha: -Math.PI / 2 },
      { a: 0, d: 0, alpha: Math.PI / 2 },
      { a: 0.088, d: 0, alpha: Math.PI / 2 },
    ],
    dFlange: 0.107,
    // Greifer Robotiq 2F-85 (Vision and Manipulation Kit): Hub 85 mm, TCP ca. 170 mm vor dem Flansch (Annahme)
    gripper: { name: 'Robotiq 2F-85', stroke: 0.085, tcp: 0.17, rotZ: -Math.PI / 4, vmax: 0.15, mass: 0.925 },
    // Gelenkgrenzen FR3 v2 (franka_description/robots/fr3v2/joint_limits.yaml, Standardtyp des mobile_fr3_duo_v0_2)
    qMin: [-2.90074, -1.83609, -2.90074, -3.07702, -2.87630, 0.43982, -3.05083],
    qMax: [2.90074, 1.83609, 2.90074, -0.11694, 2.87630, 4.62163, 3.05083],
    dqMax: [2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26], // rad/s (FR3-Datenblatt, joint_limits.yaml)
    payload: 3.0, // kg Nutzlast je FR3 (Datenblatt) inkl. Greifer – für Objekte bleiben payload − gripper.mass ≈ 2,1 kg; schwerere nur zweiarmig
    // MotionGenerator (franka_matlab_robot_utils.cpp): dq_max, ddq_max je Gelenk bei speed_factor = 1
    mg: { dq: [2.0, 2.0, 2.0, 2.0, 2.5, 2.5, 2.5], ddq: [5, 5, 5, 5, 5, 5, 5] },
    qHome: [0, -Math.PI / 4, 0, (-3 * Math.PI) / 4, 0, Math.PI / 2, Math.PI / 4], // FrankaRobotSettings.home_configuration
    reach: 0.855, // Reichweite um J2 (Kugel)
    manip: 0.7, // gute Manipulierbarkeit um J2 (Kugel)
    jointColors: ['#f03e3e', '#f76707', '#e8a200', '#37b24d', '#0ca678', '#1c7ed6', '#9c6bf0'],
    arms: ['L', 'R'],
    armName: { L: 'linker Arm', R: 'rechter Arm' },
    ip: { tmr: '192.0.2.10', R: '192.0.2.11', L: '192.0.2.12', companion: '192.0.2.50' },
    // Farben nach Herstellerbildern: TMR-Unterbau anthrazit, Oberteil weiß mit Lochblech-Deck; Spine und FR3 weiß
    // (schwarzes Band an der Armbasis); Greifer Robotiq 2F-85 schwarz
    colors: { shell: 0xf1f2f4, base: 0x3b3e43, black: 0x1b1d20, plate: 0xb9bdc2, arm: 0xf4f4f2, armJoint: 0x232528, spine: 0xf0f1f3, gripper: 0x1f2124 },
  };

  // ------------------------------------------------------------------
  // Events
  // ------------------------------------------------------------------
  const listeners = {};
  FD.on = (name, fn) => (listeners[name] = listeners[name] || []).push(fn);
  FD.emit = (name, data) => (listeners[name] || []).forEach((fn) => fn(data));

  // ------------------------------------------------------------------
  // Persistenz (localStorage, immer abgesichert)
  // ------------------------------------------------------------------
  const PREFIX = 'fr3duo-sim:';
  FD.store = {
    get(key, def) {
      try {
        const v = localStorage.getItem(PREFIX + key);
        return v == null ? def : JSON.parse(v);
      } catch (e) {
        return def;
      }
    },
    set(key, val) {
      try {
        localStorage.setItem(PREFIX + key, JSON.stringify(val));
      } catch (e) {
        /* ignorieren */
      }
    },
  };

  // ------------------------------------------------------------------
  // DOM-Helfer
  // ------------------------------------------------------------------
  FD.h = function (tag, attrs, ...children) {
    const el = document.createElement(tag);
    if (attrs) {
      for (const k in attrs) {
        const v = attrs[k];
        if (v == null || v === false) continue;
        if (k === 'class') el.className = v;
        else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
        else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
        else if (k === 'html') el.innerHTML = v;
        else if (k in el && k !== 'list' && typeof v !== 'string') el[k] = v;
        else el.setAttribute(k, v === true ? '' : v);
      }
    }
    for (const c of children.flat(Infinity)) {
      if (c == null || c === false) continue;
      el.appendChild(typeof c === 'string' || typeof c === 'number' ? document.createTextNode(String(c)) : c);
    }
    return el;
  };

  FD.download = function (filename, text, type) {
    const blob = new Blob([text], { type: type || 'text/plain;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    setTimeout(() => {
      URL.revokeObjectURL(a.href);
      a.remove();
    }, 500);
  };

  FD.fmt = (v, d = 1) => (Number.isFinite(v) ? v.toFixed(d) : '–');

  let toastTimer = null;
  FD.toast = function (msg, kind) {
    let el = document.getElementById('toast');
    if (!el) return;
    el.textContent = msg;
    el.className = 'toast show ' + (kind || '');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => (el.className = 'toast'), 2600);
  };

  // ------------------------------------------------------------------
  // Kleine lineare Algebra
  // ------------------------------------------------------------------
  FD.la = {
    /** Löst A x = b (A: n×n als Array von Zeilen) mit Gauß-Elimination */
    solve(A, b) {
      const n = A.length;
      const M = A.map((r, i) => r.slice().concat([b[i]]));
      for (let c = 0; c < n; c++) {
        let p = c;
        for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
        if (Math.abs(M[p][c]) < 1e-14) return null;
        [M[c], M[p]] = [M[p], M[c]];
        for (let r = 0; r < n; r++) {
          if (r === c) continue;
          const f = M[r][c] / M[c][c];
          for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
        }
      }
      return M.map((r, i) => r[n] / r[i]);
    },
    T(A) {
      return A[0].map((_, j) => A.map((r) => r[j]));
    },
    mul(A, B) {
      return A.map((r) => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));
    },
    mulVec(A, x) {
      return A.map((r) => r.reduce((s, v, k) => s + v * x[k], 0));
    },
    det(A) {
      const n = A.length;
      const M = A.map((r) => r.slice());
      let d = 1;
      for (let c = 0; c < n; c++) {
        let p = c;
        for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
        if (Math.abs(M[p][c]) < 1e-300) return 0;
        if (p !== c) {
          [M[c], M[p]] = [M[p], M[c]];
          d = -d;
        }
        d *= M[c][c];
        for (let r = c + 1; r < n; r++) {
          const f = M[r][c] / M[c][c];
          for (let k = c; k < n; k++) M[r][k] -= f * M[c][k];
        }
      }
      return d;
    },
    /** Eigenwerte einer symmetrischen Matrix (Jacobi-Rotationen) */
    eigSym(A) {
      const n = A.length;
      const M = A.map((r) => r.slice());
      for (let sweep = 0; sweep < 60; sweep++) {
        let off = 0;
        for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += M[i][j] * M[i][j];
        if (off < 1e-18) break;
        for (let p = 0; p < n; p++)
          for (let q = p + 1; q < n; q++) {
            if (Math.abs(M[p][q]) < 1e-300) continue;
            const th = (M[q][q] - M[p][p]) / (2 * M[p][q]);
            const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
            const c = 1 / Math.sqrt(t * t + 1),
              s = t * c;
            for (let k = 0; k < n; k++) {
              const a = M[k][p],
                b = M[k][q];
              M[k][p] = c * a - s * b;
              M[k][q] = s * a + c * b;
            }
            for (let k = 0; k < n; k++) {
              const a = M[p][k],
                b = M[q][k];
              M[p][k] = c * a - s * b;
              M[q][k] = s * a + c * b;
            }
          }
      }
      return M.map((r, i) => r[i]).sort((a, b) => b - a);
    },
  };

  // ------------------------------------------------------------------
  // Einfacher Linien-Plot (Canvas)
  // ------------------------------------------------------------------
  function niceStep(range, target) {
    const raw = range / Math.max(1, target);
    const mag = Math.pow(10, Math.floor(Math.log10(raw)));
    const n = raw / mag;
    return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
  }

  class Plot {
    constructor(canvas) {
      this.c = canvas;
      this.ctx = canvas.getContext('2d');
    }
    draw(o) {
      const c = this.c,
        ctx = this.ctx;
      // feste Größe (Offscreen-Canvas, z. B. Videobild) oder Größe im Layout
      const dpr = o.width ? o.scale || 1 : window.devicePixelRatio || 1;
      const W = o.width || c.clientWidth,
        H = o.height || c.clientHeight;
      if (!W || !H) return;
      if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) {
        c.width = Math.round(W * dpr);
        c.height = Math.round(H * dpr);
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, W, H);
      if (o.background) {
        ctx.fillStyle = o.background;
        ctx.fillRect(0, 0, W, H);
      }
      const css = getComputedStyle(document.documentElement);
      const colText = css.getPropertyValue('--muted').trim() || '#9aa';
      const colGrid = css.getPropertyValue('--grid').trim() || '#333';
      const L = 48,
        R = 8,
        T = o.title ? 18 : 8,
        B = o.xLabel ? 30 : 18;
      const pw = W - L - R,
        ph = H - T - B;
      const series = (o.series || []).filter((s) => s.data && s.data.length);
      let [x0, x1] = o.xRange || [Infinity, -Infinity];
      let [y0, y1] = o.yRange || [Infinity, -Infinity];
      const tf = o.logY ? (v) => Math.log10(Math.max(v, 1e-12)) : (v) => v;
      if (!o.xRange || !o.yRange) {
        for (const s of series)
          for (const p of s.data) {
            if (!o.xRange) {
              if (p[0] < x0) x0 = p[0];
              if (p[0] > x1) x1 = p[0];
            }
            if (!o.yRange && Number.isFinite(p[1])) {
              const v = tf(p[1]);
              if (v < y0) y0 = v;
              if (v > y1) y1 = v;
            }
          }
      } else if (o.logY) {
        y0 = tf(y0);
        y1 = tf(y1);
      }
      if (!Number.isFinite(x0)) (x0 = 0), (x1 = 1);
      if (!Number.isFinite(y0)) (y0 = 0), (y1 = 1);
      if (x1 - x0 < 1e-9) x1 = x0 + 1;
      if (y1 - y0 < 1e-9) {
        y0 -= 1;
        y1 += 1;
      } else if (!o.yRange) {
        const pad = (y1 - y0) * 0.08;
        y0 -= pad;
        y1 += pad;
      }
      const X = (x) => L + ((x - x0) / (x1 - x0)) * pw;
      const Y = (y) => T + ph - ((tf(y) - y0) / (y1 - y0)) * ph;
      const Yr = (v) => T + ph - ((v - y0) / (y1 - y0)) * ph;
      ctx.font = (o.fontSize || 10) + 'px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.lineWidth = 1;
      // Gitter
      ctx.strokeStyle = colGrid;
      ctx.fillStyle = colText;
      const xs = niceStep(x1 - x0, Math.max(2, pw / 70));
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      for (let x = Math.ceil(x0 / xs) * xs; x <= x1 + 1e-9; x += xs) {
        ctx.beginPath();
        ctx.moveTo(X(x) + 0.5, T);
        ctx.lineTo(X(x) + 0.5, T + ph);
        ctx.stroke();
        ctx.fillText(+x.toFixed(6) + '', X(x), T + ph + 3);
      }
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';
      if (o.logY) {
        for (let e = Math.ceil(y0); e <= y1; e++) {
          ctx.beginPath();
          ctx.moveTo(L, Yr(e) + 0.5);
          ctx.lineTo(L + pw, Yr(e) + 0.5);
          ctx.stroke();
          ctx.fillText('1e' + e, L - 4, Yr(e));
        }
      } else {
        const ys = niceStep(y1 - y0, Math.max(2, ph / 28));
        for (let y = Math.ceil(y0 / ys) * ys; y <= y1 + 1e-9; y += ys) {
          ctx.beginPath();
          ctx.moveTo(L, Yr(y) + 0.5);
          ctx.lineTo(L + pw, Yr(y) + 0.5);
          ctx.stroke();
          ctx.fillText(+y.toFixed(6) + '', L - 4, Yr(y));
        }
      }
      if (o.title) {
        ctx.textAlign = 'left';
        ctx.textBaseline = 'top';
        ctx.fillText(o.title, L, 3);
      }
      if (o.xLabel) {
        ctx.textAlign = 'right';
        ctx.textBaseline = 'bottom';
        ctx.fillText(o.xLabel, L + pw, H - 1);
      }
      // Linien
      ctx.save();
      ctx.beginPath();
      ctx.rect(L, T, pw, ph);
      ctx.clip();
      for (const s of series) {
        ctx.strokeStyle = s.color || colText;
        ctx.lineWidth = s.width || 1.5;
        ctx.setLineDash(s.dash || []);
        ctx.beginPath();
        let pen = false;
        for (const p of s.data) {
          if (!Number.isFinite(p[1])) {
            pen = false;
            continue;
          }
          const px = X(p[0]),
            py = Y(p[1]);
          if (!pen) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
          pen = true;
        }
        ctx.stroke();
      }
      ctx.setLineDash([]);
      if (o.hlines)
        for (const hl of o.hlines) {
          ctx.strokeStyle = hl.color;
          ctx.setLineDash([4, 4]);
          ctx.beginPath();
          ctx.moveTo(L, Y(hl.y));
          ctx.lineTo(L + pw, Y(hl.y));
          ctx.stroke();
          ctx.setLineDash([]);
        }
      if (o.cursor != null && o.cursor >= x0 && o.cursor <= x1) {
        ctx.strokeStyle = colText;
        ctx.globalAlpha = 0.8;
        ctx.beginPath();
        ctx.moveTo(X(o.cursor), T);
        ctx.lineTo(X(o.cursor), T + ph);
        ctx.stroke();
        ctx.globalAlpha = 1;
      }
      ctx.restore();
      ctx.strokeStyle = colGrid;
      ctx.strokeRect(L + 0.5, T + 0.5, pw, ph);
      // Legende
      if (o.legend !== false && series.some((s) => s.name)) {
        ctx.textAlign = 'left';
        ctx.textBaseline = 'middle';
        let lx = L + 6;
        for (const s of series) {
          if (!s.name || s.noLegend) continue;
          const w = ctx.measureText(s.name).width;
          if (lx + w + 20 > L + pw) break;
          ctx.fillStyle = s.color;
          ctx.fillRect(lx, T + 7, 10, 2);
          ctx.fillStyle = colText;
          ctx.fillText(s.name, lx + 13, T + 8);
          lx += w + 24;
        }
      }
      this.map = { X, Y, x0, x1, y0, y1, L, T, pw, ph };
    }
  }
  FD.Plot = Plot;
})();

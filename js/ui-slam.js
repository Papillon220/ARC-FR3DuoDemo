/* MobileFR3DuoSim – Reiter „Localization & Navigation“ → „SLAM & Karte“: 2D-Karte (Darstellung wie in der
 * MobileRobotSim), Betriebsart Simulation | Schatten | Zwilling, Fahren und Wegpunkte, Lidare und Kameras des TMR.
 *
 * Links:  Betriebsart & Verbindung, Basis fahren, Ziel & Wegpunkte (Klick in die Karte), SLAM, Anzeige
 * Mitte:  2D-Karte (Belegung: unbekannt grau, frei weiß, belegt schwarz), Scans beider Lidare, Bahnen, Wegpunkte,
 *         geplanter Pfad, TMR-Footprint – wahlweise neben oder statt der 3D-Ansicht
 * Rechts: Kamerabilder der vier RealSense D455 (Simulation: aus der 3D-Szene, Roboter: JPEG von twin_slam), Sensorstatus
 * SLAM selbst läuft am Roboter (ROS 2, slam_toolbox) – hier wird nur das Ergebnis angezeigt (js/slam.js).
 */
(function () {
  'use strict';
  const FD = window.FD;
  const h = FD.h;
  const U = FD.ui;
  const C = FD.config;
  const R2D = FD.R2D;
  const S = () => FD.sim;
  const SL = () => FD.slam;

  // ------------------------------------------------------------------
  // Farben (wie MobileRobotSim, js/view.js) – hell/dunkel
  // ------------------------------------------------------------------
  const LIGHT = {
    surface: '#fcfcfb',
    grid: '#e1e0d9',
    axis: '#c3c2b7',
    muted: '#6f6d68',
    ink: '#0b0b0b',
    hud: 'rgba(255,255,255,0.85)',
    halo: 'rgba(255,255,255,0.9)',
    planned: '#008300',
    driven: '#e34948',
    faulty: '#8a8984',
    est: '#2a78d6',
    route: '#9085e9',
    wp: '#6250d6',
    scanF: '#d55181',
    scanR: '#eb6834',
    cam: 'rgba(42,120,214,0.10)',
    camLine: 'rgba(42,120,214,0.45)',
    fov: 'rgba(250,178,25,0.12)',
    fovLine: 'rgba(230,150,0,0.35)',
    prot: '#d63a3a',
    warn: '#e0a800',
    slam: { unk: [200, 200, 196], free: [255, 255, 255], occ: [0, 0, 0] },
  };
  const DARK = Object.assign({}, LIGHT, {
    surface: '#18191b',
    grid: '#2c2d31',
    axis: '#4a4b51',
    muted: '#9a988f',
    ink: '#ececea',
    hud: 'rgba(28,29,32,0.85)',
    halo: 'rgba(24,25,27,0.9)',
    planned: '#4cbb6c',
    driven: '#ef6b6a',
    faulty: '#9a988f',
    est: '#5b9be8',
    scanF: '#e87ba4',
    cam: 'rgba(91,155,232,0.10)',
    camLine: 'rgba(91,155,232,0.5)',
    slam: { unk: [68, 69, 74], free: [42, 43, 47], occ: [230, 229, 223] },
  });
  let P = LIGHT;
  const setPalette = () => {
    P = document.documentElement.dataset.theme === 'light' ? LIGHT : DARK;
    mapImgVer = -1;
  };

  function niceStep(span, target) {
    const raw = span / Math.max(1, target);
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    const f = raw / p;
    return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
  }

  // ------------------------------------------------------------------
  // 2D-Kartenansicht (nach WorldView der MobileRobotSim): eingepasst, Zoom um den Mauszeiger, rechte Maustaste verschiebt
  // ------------------------------------------------------------------
  class MapView {
    constructor(canvas) {
      this.c = canvas;
      this.ctx = canvas.getContext('2d');
      this.m = { l: 44, r: 14, t: 12, b: 32 };
      this.x0 = -5;
      this.y0 = -5;
      this.w = 10;
      this.h = 10;
      this.k = 1;
      this.a = 0;
      this.b = 0;
      canvas.addEventListener(
        'wheel',
        (e) => {
          e.preventDefault();
          const r = canvas.getBoundingClientRect();
          this.zoomAt(e.clientX - r.left, e.clientY - r.top, e.deltaY < 0 ? 1.2 : 1 / 1.2);
        },
        { passive: false }
      );
      let pan = null;
      canvas.addEventListener('pointerdown', (e) => {
        if (e.button !== 1 && e.button !== 2) return;
        e.preventDefault();
        pan = [e.clientX, e.clientY];
        try {
          canvas.setPointerCapture(e.pointerId);
        } catch (err) {
          /* Zeiger bereits weg */
        }
      });
      canvas.addEventListener('pointermove', (e) => {
        if (!pan || this.k === 1) return;
        this.a += e.clientX - pan[0];
        this.b += e.clientY - pan[1];
        pan = [e.clientX, e.clientY];
        this._fit();
      });
      for (const ev of ['pointerup', 'pointercancel']) canvas.addEventListener(ev, () => (pan = null));
      canvas.addEventListener('contextmenu', (e) => e.preventDefault());
      new ResizeObserver(() => this.resize()).observe(canvas);
      this.resize();
    }
    zoomAt(px, py, f) {
      const k = Math.min(60, Math.max(1, this.k * f));
      if (k === 1) {
        this.k = 1;
        this.a = this.b = 0;
      } else {
        f = k / this.k;
        this.a = px - f * (px - this.a);
        this.b = py - f * (py - this.b);
        this.k = k;
      }
      this._fit();
    }
    resetZoom() {
      this.k = 1;
      this.a = this.b = 0;
      this._fit();
    }
    setWorld(x0, y0, w, h) {
      this.x0 = x0;
      this.y0 = y0;
      this.w = w;
      this.h = h;
      this._fit();
    }
    resize() {
      const r = this.c.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      this.dpr = dpr;
      this.cw = Math.max(50, r.width);
      this.ch = Math.max(50, r.height);
      this.c.width = Math.round(this.cw * dpr);
      this.c.height = Math.round(this.ch * dpr);
      this._fit();
    }
    _fit() {
      const m = this.m,
        aw = this.cw - m.l - m.r,
        ah = this.ch - m.t - m.b;
      const s = Math.max(1e-6, Math.min(aw / this.w, ah / this.h));
      const ox = m.l + (aw - this.w * s) / 2 - this.x0 * s;
      const oy = m.t + (ah - this.h * s) / 2 + (this.h + this.y0) * s;
      this.s = s * this.k;
      this.ox = this.a + this.k * ox;
      this.oy = this.b + this.k * oy;
    }
    /** vergrößert: Punkt (x, y) in die Mitte der Zeichenfläche schieben (Roboter folgen) */
    center(x, y) {
      if (this.k === 1) return;
      const m = this.m;
      this.a += (m.l + (this.cw - m.l - m.r) / 2 - this.X(x)) * 0.25;
      this.b += (m.t + (this.ch - m.t - m.b) / 2 - this.Y(y)) * 0.25;
      this._fit();
    }
    X(x) {
      return this.ox + x * this.s;
    }
    Y(y) {
      return this.oy - y * this.s;
    }
    toWorld(px, py) {
      return [(px - this.ox) / this.s, (this.oy - py) / this.s];
    }
    begin() {
      const g = this.ctx;
      g.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      g.fillStyle = P.surface;
      g.fillRect(0, 0, this.cw, this.ch);
      g.save();
      const m = this.m;
      g.beginPath();
      g.rect(m.l, m.t, this.cw - m.l - m.r, this.ch - m.t - m.b);
      g.clip();
      return g;
    }
    end() {
      this.ctx.restore();
    }
    image(img, x0, y0, w, h) {
      const g = this.ctx;
      g.imageSmoothingEnabled = false;
      g.drawImage(img, this.X(x0), this.Y(y0 + h), w * this.s, h * this.s);
      g.imageSmoothingEnabled = true;
    }
    axes() {
      const g = this.ctx;
      const m = this.m,
        [vx0, vy1] = this.toWorld(m.l, m.t),
        [vx1, vy0] = this.toWorld(this.cw - m.r, this.ch - m.b);
      const wx0 = Math.max(this.x0, vx0),
        wx1 = Math.min(this.x0 + this.w, vx1);
      const wy0 = Math.max(this.y0, vy0),
        wy1 = Math.min(this.y0 + this.h, vy1);
      const xs = this.X(wx0),
        xe = this.X(wx1),
        ys = this.Y(wy0),
        ye = this.Y(wy1);
      const st = niceStep(Math.max(wx1 - wx0, wy1 - wy0), Math.max(4, Math.min(12, (xe - xs) / 70)));
      g.font = '11px system-ui, -apple-system, "Segoe UI", sans-serif';
      g.fillStyle = P.muted;
      g.strokeStyle = P.axis;
      g.lineWidth = 1;
      g.textAlign = 'center';
      g.textBaseline = 'top';
      const dec = st < 0.1 ? 2 : st < 1 ? 1 : 0;
      for (let v = Math.ceil(wx0 / st) * st; v <= wx1 + 1e-9; v += st) {
        const px = Math.round(this.X(v)) + 0.5;
        g.beginPath();
        g.moveTo(px, ys);
        g.lineTo(px, ys + 4);
        g.stroke();
        g.fillText(v.toFixed(dec), px, ys + 6);
      }
      g.textAlign = 'right';
      g.textBaseline = 'middle';
      for (let v = Math.ceil(wy0 / st) * st; v <= wy1 + 1e-9; v += st) {
        const py = Math.round(this.Y(v)) + 0.5;
        g.beginPath();
        g.moveTo(xs - 4, py);
        g.lineTo(xs, py);
        g.stroke();
        g.fillText(v.toFixed(dec), xs - 7, py);
      }
      g.textAlign = 'right';
      g.textBaseline = 'bottom';
      g.fillText('x [m]', xe, this.ch - 2);
      g.save();
      g.translate(11, ye);
      g.rotate(-Math.PI / 2);
      g.textAlign = 'right';
      g.textBaseline = 'middle';
      g.fillText('y [m]', 0, 0);
      g.restore();
      if (this.k > 1) {
        g.textAlign = 'left';
        g.textBaseline = 'top';
        const txt = `Zoom ${this.k.toFixed(1).replace('.', ',')}× · Verschieben: rechte Maustaste · Doppelklick: einpassen`;
        const tw = g.measureText(txt).width;
        g.fillStyle = P.hud;
        g.fillRect(this.cw - m.r - tw - 14, m.t + 4, tw + 10, 17);
        g.fillStyle = P.muted;
        g.fillText(txt, this.cw - m.r - tw - 9, m.t + 7);
      }
    }
    polyline(pts, color, width = 2, dash = null, alpha = 1, halo = false) {
      if (!pts || pts.length < 2) return;
      if (halo) this.polyline(pts, P.halo, width + 3, dash, alpha);
      const g = this.ctx;
      g.save();
      g.globalAlpha = alpha;
      g.strokeStyle = color;
      g.lineWidth = width;
      g.lineJoin = g.lineCap = 'round';
      if (dash) g.setLineDash(dash);
      g.beginPath();
      pts.forEach((p, i) => (i ? g.lineTo(this.X(p[0]), this.Y(p[1])) : g.moveTo(this.X(p[0]), this.Y(p[1]))));
      g.stroke();
      g.restore();
    }
    /** TMR als Rechteck (Länge × Breite) mit Fahrtrichtungspfeil, mindestens minPx groß */
    robot(p, color, alpha = 1, outline = false) {
      const g = this.ctx;
      const L = C.tmr.L,
        Wd = C.tmr.W;
      const sc = Math.max(1, 14 / ((Wd / 2) * this.s));
      const l = (L / 2) * this.s * sc,
        w = (Wd / 2) * this.s * sc;
      g.save();
      g.globalAlpha = alpha;
      g.translate(this.X(p.x), this.Y(p.y));
      g.rotate(-p.th);
      g.lineWidth = 1.5;
      if (outline) {
        g.strokeStyle = color;
        g.setLineDash([4, 3]);
        g.strokeRect(-l, -w, 2 * l, 2 * w);
        g.setLineDash([]);
      } else {
        g.fillStyle = color;
        g.strokeStyle = '#ffffff';
        g.beginPath();
        g.rect(-l, -w, 2 * l, 2 * w);
        g.fill();
        g.stroke();
        g.fillStyle = '#ffffff';
        g.beginPath();
        g.moveTo(l * 0.8, 0);
        g.lineTo(-l * 0.2, -w * 0.55);
        g.lineTo(-l * 0.2, w * 0.55);
        g.closePath();
        g.fill();
      }
      g.restore();
    }
    poseMarker(p, color) {
      const g = this.ctx,
        x = this.X(p.x),
        y = this.Y(p.y);
      g.save();
      g.strokeStyle = g.fillStyle = color;
      g.lineWidth = 2.5;
      if (p.th != null) {
        const L = 20,
          hx = x + L * Math.cos(p.th),
          hy = y - L * Math.sin(p.th);
        g.beginPath();
        g.moveTo(x, y);
        g.lineTo(hx, hy);
        g.stroke();
        g.beginPath();
        g.moveTo(hx, hy);
        g.lineTo(hx - 6 * Math.cos(p.th - 0.5), hy + 6 * Math.sin(p.th - 0.5));
        g.lineTo(hx - 6 * Math.cos(p.th + 0.5), hy + 6 * Math.sin(p.th + 0.5));
        g.closePath();
        g.fill();
      }
      g.lineWidth = 3;
      g.beginPath();
      g.moveTo(x - 7, y - 7);
      g.lineTo(x + 7, y + 7);
      g.moveTo(x + 7, y - 7);
      g.lineTo(x - 7, y + 7);
      g.stroke();
      g.restore();
    }
  }

  // ------------------------------------------------------------------
  // Zustand des Reiters
  // ------------------------------------------------------------------
  const V = Object.assign(
    { view: 'split', scan: true, fov: false, fields: true, odom: true, truth: true, cams: true, follow: false, floor: false, bahn: 'plan' },
    FD.store.get('slamView', {})
  );
  const saveV = () => FD.store.set('slamView', V);
  let el = {},
    mv = null,
    active = false,
    tool = 'wp';
  let mapImg = null,
    mapImgVer = -1,
    mapImgKey = '',
    worldKey = '';

  /** Belegungskarte als Bild (1 Pixel je Zelle; unbekannt → grau, frei → weiß, belegt → schwarz; dunkel umgekehrt) */
  function mapImage(m) {
    const key = m.src + m.w + 'x' + m.h;
    if (mapImg && mapImgVer === m.version && mapImgKey === key) return mapImg;
    if (!mapImg || mapImg.width !== m.w || mapImg.height !== m.h) {
      mapImg = document.createElement('canvas');
      mapImg.width = m.w;
      mapImg.height = m.h;
    }
    const ctx = mapImg.getContext('2d');
    const img = ctx.createImageData(m.w, m.h);
    const d = img.data,
      Q = P.slam;
    for (let j = 0; j < m.h; j++)
      for (let i = 0; i < m.w; i++) {
        const v = m.data[j * m.w + i];
        const o = ((m.h - 1 - j) * m.w + i) * 4;
        let r = Q.unk;
        let wgt = 0;
        if (v >= 0) {
          const p = v / 100;
          if (p < 0.5) (r = Q.free), (wgt = Math.min(1, (0.5 - p) * 2.4));
          else (r = Q.occ), (wgt = Math.min(1, (p - 0.5) * 2.4));
        }
        d[o] = Q.unk[0] + (r[0] - Q.unk[0]) * wgt;
        d[o + 1] = Q.unk[1] + (r[1] - Q.unk[1]) * wgt;
        d[o + 2] = Q.unk[2] + (r[2] - Q.unk[2]) * wgt;
        d[o + 3] = 255;
      }
    ctx.putImageData(img, 0, 0);
    mapImgVer = m.version;
    mapImgKey = key;
    return mapImg;
  }

  /** dargestellter Weltausschnitt: Simulation = Grenzen des Szenarios, Roboter = Karte (mind. 10 m × 10 m um den Roboter) */
  function updateWorld(m) {
    let x0, y0, x1, y1;
    if (SL().mode() === 'sim') [x0, y0, x1, y1] = FD.world.bounds;
    else {
      const b = S().base;
      [x0, y0, x1, y1] = m ? [m.ox, m.oy, m.ox + m.w * m.res, m.oy + m.h * m.res] : [b.x - 5, b.y - 5, b.x + 5, b.y + 5];
      x0 = Math.min(x0, b.x - 2);
      y0 = Math.min(y0, b.y - 2);
      x1 = Math.max(x1, b.x + 2);
      y1 = Math.max(y1, b.y + 2);
      // auf ganze Meter runden, damit die Ansicht beim Wachsen der Karte nicht ständig springt
      x0 = Math.floor(x0);
      y0 = Math.floor(y0);
      x1 = Math.ceil(x1);
      y1 = Math.ceil(y1);
    }
    const key = [x0, y0, x1, y1].join(',');
    if (key !== worldKey) {
      worldKey = key;
      mv.setWorld(x0, y0, x1 - x0, y1 - y0);
    }
  }

  /** Scanpunkte in Weltkoordinaten zur geschätzten Pose: [[front …], [rear …]] als flache Arrays */
  function scanWorld(pose) {
    const out = [[], []];
    const c = Math.cos(pose.th),
      s = Math.sin(pose.th);
    if (SL().mode() === 'sim') {
      for (const b of S().scan.beams) {
        if (!b.hit) continue;
        const px = b.lx + Math.cos(b.a) * b.r,
          py = b.ly + Math.sin(b.a) * b.r;
        out[b.li || 0].push(pose.x + c * px - s * py, pose.y + s * px + c * py);
      }
      return out;
    }
    const sc = SL().scan;
    if (!sc || performance.now() - sc.t > 2000) return out;
    [sc.front, sc.rear].forEach((a, k) => {
      if (!a) return;
      for (let i = 0; i + 1 < a.length; i += 2) out[k].push(pose.x + c * a[i] - s * a[i + 1], pose.y + s * a[i] + c * a[i + 1]);
    });
    return out;
  }

  // '#rrggbb' → 'rgba(r,g,b,a)'
  const rgba = (hex, a) => `rgba(${parseInt(hex.slice(1, 3), 16)},${parseInt(hex.slice(3, 5), 16)},${parseInt(hex.slice(5, 7), 16)},${a})`;

  function wedge(pose, mx, my, yaw, fov, range, fill, stroke) {
    const g = mv.ctx;
    const c = Math.cos(pose.th),
      s = Math.sin(pose.th);
    const x = pose.x + c * mx - s * my,
      y = pose.y + s * mx + c * my;
    const a0 = pose.th + yaw;
    g.save();
    g.fillStyle = fill;
    g.strokeStyle = stroke;
    g.lineWidth = 1;
    g.beginPath();
    g.moveTo(mv.X(x), mv.Y(y));
    const n = 40;
    for (let i = 0; i <= n; i++) {
      const a = a0 - fov / 2 + (fov * i) / n;
      g.lineTo(mv.X(x + range * Math.cos(a)), mv.Y(y + range * Math.sin(a)));
    }
    g.closePath();
    g.fill();
    g.stroke();
    g.restore();
  }

  /** Schutz- und Warnfeld um den Footprint (Abstand d rundum = Rechteck mit abgerundeten Ecken, maßstäblich): in der
   *  Simulation aus S.safety, am Roboter aus state.safety von twin_node (S.safety.ext). Kräftig gefüllt, wenn verletzt. */
  function fieldInfo() {
    const Sm = S(),
      sf = Sm.safety,
      ext = sf.ext;
    if (SL().mode() !== 'sim' && !ext) return null; // Roboter meldet keine Felder (twin_node vor V1.6.5 bzw. nicht verbunden)
    if (ext ? !ext.on : !sf.enabled || sf.muted) return { off: true, ext };
    const f = ext ? { prot: ext.prot, warn: ext.warn } : Sm.safetyFields(Math.hypot(Sm.vel.vx, Sm.vel.vy));
    if (f.prot == null || f.warn == null) return null;
    const foot = ext && ext.foot ? ext.foot : [C.tmr.L / 2, C.tmr.W / 2];
    return { ext, prot: f.prot, warn: f.warn, foot, state: sf.state, scale: sf.scale, dmin: sf.minDist };
  }
  function fieldPath(pose, foot, d) {
    const g = mv.ctx;
    const c = Math.cos(pose.th),
      s = Math.sin(pose.th);
    const [hx, hy] = foot;
    g.beginPath();
    // Ecken gegen den Uhrzeigersinn: vorne links, hinten links, hinten rechts, vorne rechts – je Viertelkreis Radius d
    const corners = [
      [hx, hy, 0],
      [-hx, hy, Math.PI / 2],
      [-hx, -hy, Math.PI],
      [hx, -hy, (3 * Math.PI) / 2],
    ];
    let first = true;
    for (const [cx, cy, a0] of corners)
      for (let i = 0; i <= 8; i++) {
        const a = a0 + (i / 8) * (Math.PI / 2);
        const px = cx + d * Math.cos(a),
          py = cy + d * Math.sin(a);
        const X = mv.X(pose.x + c * px - s * py),
          Y = mv.Y(pose.y + s * px + c * py);
        if (first) g.moveTo(X, Y);
        else g.lineTo(X, Y);
        first = false;
      }
    g.closePath();
  }
  function drawFields(pose) {
    const fi = fieldInfo();
    if (!fi || fi.off) return;
    const g = mv.ctx;
    g.save();
    g.lineWidth = 1.5;
    for (const [d, col, hit] of [
      [fi.warn, P.warn, fi.state === 'warn'],
      [fi.prot, P.prot, fi.state === 'schutz'],
    ]) {
      fieldPath(pose, fi.foot, d);
      g.fillStyle = rgba(col, hit ? 0.32 : 0.1);
      g.strokeStyle = rgba(col, hit ? 1 : 0.75);
      g.fill();
      g.stroke();
    }
    g.restore();
  }

  function drawWaypoints() {
    const N = FD.nav,
      RT = N.route;
    if (RT.pts.length > 1) mv.polyline(RT.pts.map((p) => [p.x, p.y]).concat(RT.loop && RT.pts.length > 2 ? [[RT.pts[0].x, RT.pts[0].y]] : []), P.route, 1.6, [6, 5], 0.95);
    const g = mv.ctx;
    g.save();
    g.font = '600 11px system-ui, -apple-system, "Segoe UI", sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    RT.pts.forEach((p, i) => {
      const x = mv.X(p.x),
        y = mv.Y(p.y);
      const reached = RT.running && i < RT.cur;
      const col = RT.sel === i ? '#e8590c' : reached ? '#8a8984' : P.wp;
      if (p.th != null) {
        g.strokeStyle = col;
        g.lineWidth = 2.5;
        g.beginPath();
        g.moveTo(x, y);
        g.lineTo(x + 20 * Math.cos(p.th), y - 20 * Math.sin(p.th));
        g.stroke();
      }
      g.fillStyle = col;
      g.strokeStyle = '#ffffff';
      g.lineWidth = 2;
      g.beginPath();
      g.arc(x, y, 9, 0, 2 * Math.PI);
      g.fill();
      g.stroke();
      g.fillStyle = '#ffffff';
      g.fillText(String(i + 1), x, y + 0.5);
    });
    g.restore();
  }

  function draw() {
    if (!mv) return;
    const sl = SL(),
      Sm = S(),
      N = FD.nav;
    const mode = sl.mode();
    const m = sl.currentMap();
    updateWorld(m);
    const est = sl.estPose();
    if (V.follow && est) mv.center(est.x, est.y);
    const g = mv.begin();
    // Karte
    if (m) mv.image(mapImage(m), m.ox, m.oy, m.w * m.res, m.h * m.res);
    else {
      g.fillStyle = `rgb(${P.slam.unk.join(',')})`;
      g.fillRect(0, 0, mv.cw, mv.ch);
    }
    // Sichtbereiche
    // je Lidar eigene Farbe wie seine Scanpunkte (vorne rosa, hinten orange), dünne Füllung – Überlappung bleibt lesbar
    if (est && V.fov)
      for (const L of sl.lidarMounts()) if (sl.lidars[L.id]) {
        const col = L.id === 'front' ? P.scanF : P.scanR;
        wedge(est, L.x, L.y, L.yaw, L.fov, 2.5, rgba(col, 0.06), rgba(col, 0.6));
      }
    if (est && V.cams)
      for (const id of sl.CAMS) {
        if (!sl.camsOn[id]) continue;
        const cm = C.cams[id];
        wedge(est, cm.x, cm.y, cm.yaw, 87 * FD.D2R, 1.2, P.cam, P.camLine);
      }
    // Schutz- und Warnfeld
    if (est && V.fields) drawFields(est);
    // Bahnen
    if (V.odom) mv.polyline(sl.trailOdom, P.faulty, 1.6, [5, 4]);
    if (mode === 'sim' && V.truth) mv.polyline(sl.trailTrue, P.driven, 2, [7, 4]);
    mv.polyline(sl.trail, P.est, 2.2);
    // Scans beider Lidare
    if (est && V.scan) {
      const sw = scanWorld(est);
      [P.scanF, P.scanR].forEach((col, k) => {
        if (!sl.lidars[k ? 'rear' : 'front']) return;
        g.fillStyle = col;
        const a = sw[k];
        for (let i = 0; i + 1 < a.length; i += 2) g.fillRect(mv.X(a[i]) - 1.5, mv.Y(a[i + 1]) - 1.5, 3, 3);
      });
    }
    // Pfad und Wegpunkte
    if (N.path && (!N.grid || mode !== 'sim')) mv.polyline(N.path, P.planned, 2.2, null, 0.95, true);
    if (N.active() && N.look) {
      g.fillStyle = P.planned;
      g.beginPath();
      g.arc(mv.X(N.look[0]), mv.Y(N.look[1]), 3.5, 0, 2 * Math.PI);
      g.fill();
    }
    drawWaypoints();
    if (N.goal && (N.active() || N.state === 'planned') && !N.route.running) mv.poseMarker(N.goal, P.planned);
    if (drag && drag.kind !== 'move' && drag.moved) mv.poseMarker({ x: drag.x, y: drag.y, th: drag.th }, tool === 'pose' ? P.est : P.wp);
    // Roboter: geschätzte Pose (Simulation zusätzlich wahre Pose als gestrichelter Umriss)
    if (mode === 'sim' && V.truth) mv.robot(Sm.base, P.driven, 0.9, true);
    if (est) mv.robot(est, P.est);
    mv.end();
    mv.axes();
    // Hinweis ohne Karte
    if (!m) {
      g.font = '13px system-ui, -apple-system, "Segoe UI", sans-serif';
      g.fillStyle = P.muted;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      const txt =
        mode === 'sim'
          ? 'Noch keine Karte – „Kartierung aktiv“ einschalten und fahren'
          : !sl.connected
            ? 'SLAM-Brücke (twin_slam, Port ' + sl.port + ') nicht verbunden'
            : 'Warte auf die Karte von slam_toolbox …';
      g.fillText(txt, mv.cw / 2, mv.ch / 2);
    }
    hud(m, est);
  }

  function hud(m, est) {
    const sl = SL(),
      mode = sl.mode();
    const f = (x, d) => (x == null || !Number.isFinite(x) ? '–' : x.toFixed(d));
    const lines = [];
    lines.push(mode === 'sim' ? 'Simulation · Kartierung im Browser' : (mode === 'twin' ? 'Zwilling' : 'Schatten') + ' · SLAM am Roboter');
    if (est) lines.push(`Pose ${f(est.x, 2)} | ${f(est.y, 2)} m · ${f(est.th * R2D, 1)}°`);
    else lines.push('keine SLAM-Pose');
    if (m) lines.push(`Karte ${m.w} × ${m.h} Zellen · ${f(m.res * 100, 0)} cm · ${f(m.w * m.res, 1)} × ${f(m.h * m.res, 1)} m`);
    if (mode !== 'sim' && sl.status) {
      const st = sl.status;
      lines.push(`SLAM: ${{ mapping: 'kartiert', paused: 'pausiert', no_map: 'noch keine Karte', off: 'aus', waiting: 'wartet auf Scans' }[st.slam] || st.slam || '–'}${st.map && st.map.age != null ? ` · Karte ${f(st.map.age, 0)} s alt` : ''}`);
    }
    if (V.fields) {
      const fi = fieldInfo();
      if (fi && fi.off) lines.push(fi.ext ? (fi.ext.avail === false ? 'Felder am Roboter nicht eingerichtet (scan_safety:=false)' : 'Felder am Roboter ABGESCHALTET') : 'Sicherheitsfelder aus');
      else if (fi) {
        const st =
          fi.state === 'schutz'
            ? 'Schutzfeld – Stopp'
            : fi.state === 'warn'
              ? `Warnfeld – ${f(fi.scale * 100, 0)} %`
              : fi.state === 'teil' || fi.state === 'ohne'
                ? 'Lidar fehlt – max. 0,1 m/s'
                : 'frei';
        const dm = Number.isFinite(fi.dmin) ? ` · Abstand ${f(fi.dmin, 2)} m` : '';
        lines.push(`Felder${fi.ext ? ' (Roboter)' : ''}: ${st} · Schutz ${f(fi.prot, 2)} m · Warn ${f(fi.warn, 2)} m${dm}`);
      }
    }
    if (cursorW) lines.push(`Zeiger ${f(cursorW[0], 2)} | ${f(cursorW[1], 2)} m`);
    el.hud.textContent = lines.join('\n');
  }

  // ------------------------------------------------------------------
  // Maus in der Karte: Wegpunkt/Ziel/Startpose setzen (Ziehen = Ausrichtung), Wegpunkt verschieben
  // ------------------------------------------------------------------
  let drag = null,
    cursorW = null;
  function hitWp(px, py) {
    const RT = FD.nav.route;
    for (let i = RT.pts.length - 1; i >= 0; i--) if (Math.hypot(mv.X(RT.pts[i].x) - px, mv.Y(RT.pts[i].y) - py) < 11) return i;
    return -1;
  }
  function bindMouse(cv) {
    const pos = (e) => {
      const r = cv.getBoundingClientRect();
      return [e.clientX - r.left, e.clientY - r.top];
    };
    cv.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      const [px, py] = pos(e);
      const [x, y] = mv.toWorld(px, py);
      const i = tool === 'wp' ? hitWp(px, py) : -1;
      drag = i >= 0 ? { kind: 'move', i, px, py, moved: false } : tool === 'view' ? null : { kind: tool, x, y, px, py, th: null, moved: false };
      if (i >= 0) FD.nav.routeSelect(i);
      if (drag)
        try {
          cv.setPointerCapture(e.pointerId);
        } catch (err) {
          /* egal */
        }
    });
    cv.addEventListener('pointermove', (e) => {
      const [px, py] = pos(e);
      cursorW = mv.toWorld(px, py);
      if (!drag) return;
      if (Math.hypot(px - drag.px, py - drag.py) > 5) drag.moved = true;
      if (drag.kind === 'move') {
        if (!drag.moved) return;
        const p = FD.nav.route.pts[drag.i];
        if (p) [p.x, p.y] = cursorW;
      } else if (drag.moved) drag.th = Math.atan2(-(py - drag.py), px - drag.px);
    });
    cv.addEventListener('pointerleave', () => (cursorW = null));
    cv.addEventListener('pointerup', (e) => {
      if (!drag || e.button !== 0) return;
      const d = drag;
      drag = null;
      if (d.kind === 'move') {
        if (d.moved) FD.nav.routeChanged();
        return;
      }
      const p = { x: d.x, y: d.y, th: d.th };
      if (d.kind === 'wp') {
        if (p.th == null) {
          // ohne Ziehen: Ausrichtung des vorigen Punkts bzw. der aktuellen Pose übernehmen
          const RT = FD.nav.route;
          const prev = RT.pts.length ? RT.pts[RT.pts.length - 1] : SL().estPose() || S().base;
          p.th = prev.th != null ? prev.th : 0;
        }
        FD.nav.routeAdd(p);
      } else if (d.kind === 'goal') {
        if (p.th == null) p.th = (SL().estPose() || S().base).th;
        goPose(p, 'Ziel');
      } else if (d.kind === 'pose') setStartPose(p);
    });
    cv.addEventListener('dblclick', () => mv.resetZoom());
    cv.addEventListener('wheel', (e) => {
      // Mausrad über einem Wegpunkt dreht ihn (5°, Umschalt 1°) statt zu zoomen
      const [px, py] = pos(e);
      const i = hitWp(px, py);
      if (i < 0) return;
      e.stopImmediatePropagation();
      e.preventDefault();
      FD.nav.routeRotate(i, (e.deltaY < 0 ? 1 : -1) * (e.shiftKey ? 1 : 5) * FD.D2R);
    }, { capture: true, passive: false });
  }
  function setStartPose(p) {
    if (SL().mode() !== 'sim') return FD.toast('Startpose nur in der Simulation – am Roboter bestimmt slam_toolbox die Pose', 'warn');
    if (p.th == null) p.th = S().base.th;
    FD.loc.on = true;
    FD.loc.init(p, { xy: 0.25, th: 0.2 });
    FD.loc.resetOdom(p);
    FD.toast('Startpose für AMCL und Odometrie gesetzt (wie „2D Pose Estimate“ in RViz)', 'ok');
  }

  // ------------------------------------------------------------------
  // Fahren (Ziel, Wegpunkte) – im Zwilling auch der reale Roboter (Totmann), Planung auf der SLAM-Karte
  // ------------------------------------------------------------------
  function driveOpts() {
    const o = { fr3: true, heading: 'interp' };
    if (V.bahn === 'line') o.straight = true;
    return SL().navOpts(o);
  }
  function canDrive() {
    const mode = SL().mode();
    if (mode === 'shadow') return FD.toast('Schatten zeigt den Roboter nur an – zum Fahren auf „Zwilling“ umschalten', 'warn'), null;
    if (S().estop) return FD.toast('Erst Not-Halt quittieren', 'warn'), null;
    const o = driveOpts();
    if (o.noSlam) return FD.toast('Keine SLAM-Pose vom Roboter (twin_slam/slam_toolbox läuft?) – ohne Karte keine Zielfahrt', 'warn'), null;
    if (mode === 'twin' && !o.grid && !o.straight) return FD.toast('Noch keine SLAM-Karte zum Planen – „Gerade“ wählen oder warten', 'warn'), null;
    if (FD.task.running) FD.task.stop();
    return o;
  }
  const who = () => (SL().mode() === 'twin' ? ' – Simulation und Roboter fahren bei gedrücktem Totmann (Shift/RB)' : '');
  function goPose(p, name) {
    const o = canDrive();
    if (!o) return;
    const ok = FD.nav.go(Object.assign({ name: name || 'Ziel' }, p), null, o);
    if (ok !== false) FD.toast(`${name || 'Ziel'} wird angefahren (${V.bahn === 'line' ? 'Gerade' : 'A*-Planer'})${who()}`, 'ok');
  }
  function runRoute() {
    const N = FD.nav;
    if (!N.route.pts.length) return FD.toast('Keine Wegpunkte gesetzt – Werkzeug „Wegpunkt“ und in die Karte klicken', 'warn');
    const o = canDrive();
    if (!o) return;
    N.routeRun(o);
    if (N.route.running) FD.toast(`Route mit ${N.route.pts.length} Wegpunkten${who()}`, 'ok');
  }
  function planRoute() {
    const N = FD.nav,
      RT = N.route;
    if (!RT.pts.length) return FD.toast('Keine Wegpunkte gesetzt', 'warn');
    const o = driveOpts();
    if (o.noSlam) return FD.toast('Keine SLAM-Pose vom Roboter', 'warn');
    const g = RT.pts.map((p, i) => Object.assign({}, p, { wp: i }));
    if (RT.loop && g.length > 1) g.push(Object.assign({}, g[0]));
    const r = N.planOnly(g[g.length - 1], g.slice(0, -1), o);
    FD.toast(r.ok ? `Pfad geplant: ${r.stats.length.toFixed(2)} m` : 'Planung fehlgeschlagen: ' + r.msg, r.ok ? 'ok' : 'err');
  }

  // ------------------------------------------------------------------
  // Aufbau: linke Spalte
  // ------------------------------------------------------------------
  const headCard = (title, extra, ...children) => h('div', { class: 'card' }, h('h3', { class: 'f3-head' }, h('span', null, title), extra), ...children);

  function buildLeft(pane) {
    const TW = FD.twin,
      sl = SL();
    // Betriebsart & Verbindung
    el.mode = U.seg(
      [
        ['sim', 'Simulation', 'Nur Simulation: Lidare, Kameras und Kartierung im Browser'],
        ['shadow', 'Schatten', 'Realer TMR: Karte, Pose, Scans und Kamerabilder anzeigen (nur lesen)'],
        ['twin', 'Zwilling', 'Realer TMR: Fahrbefehle und Wegpunkte gehen an Simulation und Roboter (Totmann Shift/RB)'],
      ],
      sl.mode(),
      (v) => {
        // Adresse aus dem Eingabefeld übernehmen, falls noch nicht verbunden
        if (v !== 'sim' && !TW.connected && !TW.ws) TW.url = urlIn.value.trim();
        sl.setMode(v);
      }
    );
    const urlIn = h('input', { type: 'text', value: TW.url, class: 'mono f3-url', title: 'twin_node auf dem Companion-PC; die SLAM-Brücke twin_slam läuft auf demselben Rechner (Port 9091)' });
    const target = U.sel(
      [
        ['ws://192.0.2.50:9090', 'realer TMR'],
        ['ws://localhost:9090', 'Test-Roboter'],
      ],
      TW.url,
      (v) => (urlIn.value = v)
    );
    el.urlIn = urlIn;
    el.conBtn = U.btn('Verbinden', () => {
      if (TW.connected || TW.ws) return sl.setMode('sim');
      TW.url = urlIn.value.trim();
      TW.connect(TW.url);
      if (TW.mode !== 'shadow' && TW.mode !== 'twin') TW.setMode('shadow');
    }, 'small primary');
    el.dead = h('div', { class: 'f3-dead' });
    el.con = h('div', { class: 'kv f3-kv' });
    pane.appendChild(headCard('Betriebsart', null, el.mode, h('div', { class: 'row f3-row' }, target, urlIn, el.conBtn), el.dead, el.con));

    // Basis fahren
    const dirs = [
      ['↖', 1, 1],
      ['↑', 1, 0],
      ['↗', 1, -1],
      ['←', 0, 1],
      ['■', 0, 0],
      ['→', 0, -1],
      ['↙', -1, 1],
      ['↓', -1, 0],
      ['↘', -1, -1],
    ];
    const pad = h('div', { class: 'dpad f3-dpad' });
    for (const [l, vx, vy] of dirs) {
      if (l === '■') pad.appendChild(U.btn('■', () => {
        S().setBaseCmd(0, 0, 0, 'manual');
        FD.nav.cancel();
      }, 'stopbtn', 'Stopp (auch laufende Zielfahrt)'));
      else pad.appendChild(U.holdBtn(l, () => Object.assign(U.manual, { vx, vy, w: 0 }), () => Object.assign(U.manual, { vx: 0, vy: 0, w: 0 }), '', 'Tasten W/A/S/D'));
    }
    const rot = h('div', { class: 'f3-rot' }, U.holdBtn('⟲', () => (U.manual.w = 1), () => (U.manual.w = 0), '', 'Drehen links (Q)'), U.holdBtn('⟳', () => (U.manual.w = -1), () => (U.manual.w = 0), '', 'Drehen rechts (E)'));
    const frame = U.seg(
      [
        ['robot', 'Roboter-KS'],
        ['world', 'Karten-KS'],
      ],
      U.driveFrame,
      (v) => {
        U.driveFrame = v;
        FD.store.set('driveFrame', v);
      }
    );
    el.base = h('div', { class: 'kv f3-kv mono' });
    el.vSl = U.slider('v_max', S().vScale, 0.05, 1, 0.05, (v) => (S().vScale = v), { factor: C.tmr.vmax, unit: 'm/s', digits: 2 });
    // Schutz-/Warnfeld: Simulation = S.safety.enabled, Schatten/Zwilling = am Roboter (twin_node, {t:'safety', on})
    el.safety = U.chk(
      'Schutz-/Warnfeld aktiv',
      S().safety.enabled,
      (v) => {
        if (SL().mode() === 'sim') S().safety.enabled = v;
        else FD.twin.setSafety(v);
      },
      'Warnfeld verlangsamt, Schutzfeld stoppt die Basis (Lidar-Scans). Am Roboter gilt das für Browser und Gamepad und geht automatisch wieder an, wenn der letzte Browser getrennt wird. Die Schutzfelder im nanoScan3 selbst bleiben immer aktiv.'
    );
    el.safetyInfo = h('span', { class: 'f3-small' });
    pane.appendChild(U.card('Basis fahren', h('div', { class: 'f3-drive' }, pad, h('div', { class: 'f3-drive-side' }, rot, frame, el.base)), el.vSl, h('div', { class: 'row sl-safety' }, el.safety, el.safetyInfo)));

    // Ziel & Wegpunkte
    el.tool = U.seg(
      [
        ['view', 'Ansehen', 'Klicks in die Karte setzen nichts (Zoom: Mausrad, Verschieben: rechte Maustaste)'],
        ['wp', 'Wegpunkt', 'Klick = Wegpunkt anhängen, Ziehen = Ausrichtung; vorhandenen Punkt ziehen = verschieben, Mausrad darüber = drehen'],
        ['goal', 'Ziel', 'Klick = Ziel sofort anfahren, Ziehen = Ausrichtung'],
        ['pose', 'Startpose', 'Nur Simulation: Startpose für AMCL und Odometrie (wie „2D Pose Estimate“ in RViz)'],
      ],
      tool,
      (v) => (tool = v)
    );
    const bahn = U.sel(
      [
        ['plan', 'A*-Planer'],
        ['line', 'Gerade'],
      ],
      V.bahn,
      (v) => {
        V.bahn = v;
        saveV();
      }
    );
    bahn.title = 'A*-Planer: kollisionsfreier Weg (Simulation: Umgebung, Roboter: SLAM-Karte, unbekannt = gesperrt) · Gerade: Verbindungslinie, Footprint wird geprüft';
    const RT = FD.nav.route;
    el.rmode = U.seg(
      [
        ['pass', 'Durchfahren', 'ein durchgehender Weg über alle Punkte ohne Halt'],
        ['stop', 'Anhalten', 'jeden Punkt einzeln anfahren, dort anhalten und ausrichten'],
      ],
      RT.mode,
      (v) => (RT.mode = v)
    );
    el.loop = U.chk('Rundkurs', RT.loop, (v) => {
      RT.loop = v;
      FD.emit('route');
    });
    el.rlist = h('div', { class: 'f3-tlist f3-rlist sl-rlist' });
    el.rinfo = h('span', { class: 'f3-small muted f3-rinfo' });
    pane.appendChild(
      U.card(
        'Ziel & Wegpunkte (Klick in die Karte)',
        el.tool,
        h('div', { class: 'row f3-row' }, U.btn('▶ Route', runRoute, 'small primary', 'alle Wegpunkte der Reihe nach abfahren (im Zwilling auch den realen Roboter)'), U.btn('■', () => FD.nav.cancel(), 'small', 'Fahrt stoppen'), U.btn('Planen', planRoute, 'small', 'Gesamtpfad über alle Wegpunkte planen und anzeigen'), bahn, el.rinfo),
        h('div', { class: 'row f3-row f3-nowrap' }, el.rmode, el.loop),
        h(
          'div',
          { class: 'row f3-row' },
          U.btn('+ Ist-Pose', () => {
            const p = SL().estPose() || S().base;
            FD.nav.routeAdd({ x: p.x, y: p.y, th: p.th });
          }, 'small', 'aktuelle (geschätzte) Pose als Wegpunkt anhängen'),
          U.btn('↶', () => FD.nav.routeRemove(), 'small', 'letzten Wegpunkt entfernen'),
          U.btn('✕ alle', () => FD.nav.routeClear(), 'small', 'alle Wegpunkte löschen')
        ),
        el.rlist
      )
    );
    const fillRoute = () => {
      el.rmode.set(RT.mode);
      el.loop.input.checked = RT.loop;
      el.rlist.innerHTML = '';
      if (!RT.pts.length) return el.rlist.appendChild(h('div', { class: 'muted f3-small' }, 'Noch keine Wegpunkte – Werkzeug „Wegpunkt“ wählen und in die Karte klicken.'));
      RT.pts.forEach((p, i) =>
        el.rlist.appendChild(
          h(
            'div',
            { class: 'f3-trow f3-rrow hov' + (RT.sel === i ? ' sel' : '') + (RT.running && RT.cur === i ? ' cur' : ''), onclick: () => FD.nav.routeSelect(RT.sel === i ? -1 : i) },
            h('span', { class: 'mono' }, String(i + 1)),
            h('span', { class: 'f3-tname' }, p.name),
            h('span', { class: 'mono muted' }, `${p.x.toFixed(2)} | ${p.y.toFixed(2)} · ${p.th != null ? (p.th * R2D).toFixed(0) + '°' : '–'}`),
            h(
              'span',
              { class: 'nowrap', onclick: (e) => e.stopPropagation() },
              U.btn('▶', () => goPose({ x: p.x, y: p.y, th: p.th }, 'Wegpunkt ' + p.name), 'small icon', 'nur diesen Punkt anfahren'),
              U.btn('↺', (e) => FD.nav.routeRotate(i, (e && e.shiftKey ? 5 : 15) * FD.D2R), 'small icon', '15° gegen den Uhrzeigersinn (Umschalt: 5°)'),
              U.btn('↻', (e) => FD.nav.routeRotate(i, -(e && e.shiftKey ? 5 : 15) * FD.D2R), 'small icon', '15° im Uhrzeigersinn (Umschalt: 5°)'),
              U.btn('✕', () => FD.nav.routeRemove(i), 'small icon', 'löschen')
            )
          )
        )
      );
    };
    FD.on('route', fillRoute);
    fillRoute();

    // SLAM
    const M = FD.mapping;
    el.simSlam = h(
      'div',
      null,
      h(
        'div',
        { class: 'row f3-row' },
        (el.mapOn = U.chk('Kartierung aktiv', M.on, (v) => {
          M.on = v;
          if (v && M.src === 'amcl' && !FD.loc.on) startAmcl();
        })),
        U.btn('Karte löschen', () => {
          M.clear();
          SL().clearTrails();
        }, 'small'),
        U.btn('⬇ PGM', () => exportPgm(), 'small', 'Karte im ROS-map_server-Format')
      ),
      h('div', { class: 'f3-small muted' }, 'Pose für die Kartierung:'),
      (el.mapSrc = U.seg(
        [
          ['truth', 'wahre Pose', 'ideale Lokalisierung'],
          ['odom', 'Odometrie', 'Koppelnavigation – die Karte verzerrt mit der Drift'],
          ['amcl', 'AMCL', 'Partikelfilter auf der bekannten Karte (Einstellungen: Unterreiter Lokalisierung)'],
        ],
        M.src,
        (v) => {
          M.src = v;
          if (v === 'amcl' && !FD.loc.on) startAmcl();
        }
      ))
    );
    el.robSlam = h(
      'div',
      null,
      h(
        'div',
        { class: 'row f3-row' },
        (el.pauseBtn = U.btn('⏸ Pause', () => SL().action(SL().status && SL().status.slam === 'paused' ? 'resume' : 'pause'), 'small', 'Keine neuen Scans an slam_toolbox (Karte bleibt erhalten) bzw. weiter kartieren')),
        U.btn('Karte speichern', () => {
          const n = prompt('Name der Karte (auf dem Companion unter ~/maps/<Name>.pgm/.yaml und .posegraph):', 'labor_' + new Date().toISOString().slice(0, 10));
          if (n) SL().action('save', n.replace(/[^\w.-]/g, '_'));
        }, 'small', 'slam_toolbox: Karte (map_server-Format) und Posengraph auf dem Companion speichern'),
        U.btn('Karte laden …', () => openLoadDialog(), 'small', 'Gespeicherte Karte vom Companion (~/maps) auswählen, Vorschau ansehen, Startpose wählen und laden'),
        U.btn('Neu beginnen', () => {
          if (confirm('Karte auf dem Roboter verwerfen und neu kartieren?')) SL().action('reset');
        }, 'small', 'slam_toolbox zurücksetzen (neue, leere Karte)'),
        U.btn('⬇ PGM', () => exportPgm(), 'small', 'empfangene Karte hier im Browser als PGM speichern')
      )
    );
    el.lid = [
      U.chk('Lidar vorne links (nanoScan3, .60)', SL().lidars.front, (v) => SL().setLidar('front', v)),
      U.chk('Lidar hinten rechts (nanoScan3, .61)', SL().lidars.rear, (v) => SL().setLidar('rear', v)),
    ];
    el.unk = U.chk('unbekannte Fläche befahrbar (Planung)', SL().cfg.unknownFree, (v) => SL().setCfg('unknownFree', v), 'Standard: A* plant nur über als frei kartierte Zellen');
    el.slamInfo = h('div', { class: 'kv f3-kv' });
    pane.appendChild(U.card('SLAM', el.simSlam, el.robSlam, h('div', { class: 'sl-lid' }, ...el.lid), el.unk, el.slamInfo));

    // Anzeige
    el.view = U.seg(
      [
        ['2d', '2D', 'nur die 2D-Karte'],
        ['split', '2D + 3D', 'Karte links, 3D-Ansicht rechts'],
        ['3d', '3D', 'nur die 3D-Ansicht'],
      ],
      V.view,
      (v) => {
        V.view = v;
        saveV();
        layout();
      }
    );
    const opt = (k, label, title, cb) =>
      U.chk(label, V[k], (v) => {
        V[k] = v;
        saveV();
        if (cb) cb(v);
      }, title);
    pane.appendChild(
      U.card(
        'Anzeige',
        h('div', { class: 'row f3-row' }, el.view, U.btn('Einpassen', () => mv && mv.resetZoom(), 'small', 'ganze Karte zeigen (auch Doppelklick in die Karte)'), U.btn('Bahnen löschen', () => SL().clearTrails(), 'small')),
        h(
          'div',
          { class: 'sl-opts' },
          opt('scan', 'Scanpunkte', 'Messpunkte beider Lidare an der geschätzten Pose'),
          opt('fov', 'Lidar-Sichtbereich', '275° je Lidar, Farbe wie seine Scanpunkte (gezeichnet bis 2,5 m)'),
          opt('fields', 'Schutz-/Warnfeld', 'Schutzfeld (rot) = 6 cm + Bremsweg → Stopp, Warnfeld (gelb) → langsamer; wachsen mit der Soll-Geschwindigkeit. Am Roboter rechnet sie twin_node aus den echten Scans (für Browser und Gamepad).'),
          opt('cams', 'Kamera-Sichtfelder', 'RealSense D455, 87° horizontal'),
          opt('odom', 'Odometrie-Bahn', 'Koppelnavigation ohne SLAM-Korrektur (grau gestrichelt)'),
          opt('truth', 'wahre Pose (Sim)', 'nur Simulation: wahre Bahn und Pose rot gestrichelt'),
          opt('follow', 'Roboter folgen', 'vergrößerte Ansicht folgt dem Roboter'),
          opt('floor', 'Karte auf 3D-Boden', 'SLAM-Karte als Bodentextur der 3D-Ansicht', () => applyFloor())
        )
      )
    );
  }
  function startAmcl() {
    FD.loc.on = true;
    if (!FD.loc.est) FD.loc.init(S().base, { xy: 0.1, th: 0.05 });
    FD.toast('AMCL eingeschaltet (Start an der wahren Pose)');
  }
  // ---------------- Gespeicherte Karte laden (Dialog) ----------------
  const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
  let dlg = null;
  /** Dialog: Karten auf dem Companion (~/maps) auflisten, Vorschau zeigen, Startpose wählen (Startpunkt der Karte oder per
   *  Klick + Ziehen in der Vorschau) und laden – slam_toolbox kartiert danach auf der geladenen Karte weiter */
  function openLoadDialog() {
    const sl = SL();
    if (sl.mode() === 'sim' || !sl.connected) return FD.toast('Karte laden geht nur mit Verbindung zum Roboter (Schatten/Zwilling, SLAM-Brücke)', 'warn');
    if (dlg) return;
    const st = { sel: null, mode: 'first', pose: null, drag: false, view: null };
    const list = h('div', { class: 'sl-maps' }, h('div', { class: 'muted sl-maps-empty' }, 'Lade Liste …'));
    const cv = h('canvas', { class: 'sl-prev' });
    const info = h('div', { class: 'sl-dlg-info' });
    const bLoad = U.btn('Laden', () => doLoad(), 'primary', 'Karte in slam_toolbox laden – die aktuelle Karte wird verworfen');
    const bDel = U.btn('Löschen', () => doDel(), 'small', 'Karte auf dem Companion löschen');
    const seg = U.seg(
      [
        ['first', 'Startpunkt der Karte', 'Der Roboter steht dort, wo die Kartierung damals begonnen hat'],
        ['pose', 'Startpose setzen', 'In der Vorschau klicken (Position) und ziehen (Blickrichtung)'],
      ],
      st.mode,
      (v) => {
        st.mode = v;
        draw();
        update();
      }
    );
    dlg = h(
      'div',
      { class: 'sl-modal', onclick: (e) => e.target === dlg && close() },
      h(
        'div',
        { class: 'sl-dlg', role: 'dialog', 'aria-label': 'Karte laden' },
        h('div', { class: 'sl-dlg-head' }, h('h3', null, 'Gespeicherte Karte laden'), U.btn('↻', () => SL().requestMaps(), 'small', 'Liste neu laden'), U.btn('✕', () => close(), 'small', 'Schließen (Esc)')),
        h('div', { class: 'sl-dlg-body' }, list, h('div', { class: 'sl-prev-wrap' }, cv, h('div', { class: 'row f3-row' }, seg))),
        info,
        h('div', { class: 'sl-dlg-foot' }, bDel, h('span', { class: 'sl-grow' }), U.btn('Abbrechen', () => close(), 'small'), bLoad)
      )
    );
    document.body.appendChild(dlg);
    const onKey = (e) => {
      if (e.key === 'Escape') close();
      e.stopPropagation(); // Tastatur-Steuerung der Simulation nicht auslösen
    };
    window.addEventListener('keydown', onKey, true);
    function close() {
      window.removeEventListener('keydown', onKey, true);
      if (dlg) dlg.remove();
      dlg = null;
    }
    dlg._list = renderList;
    dlg._draw = draw;
    SL().requestMaps();
    renderList();
    update();

    function sel() {
      return SL().maps && SL().maps.list.find((m) => m.name === st.sel);
    }
    function renderList() {
      const M = SL().maps;
      list.innerHTML = '';
      if (!M) return list.appendChild(h('div', { class: 'muted sl-maps-empty' }, 'Lade Liste …'));
      if (!M.list.length) return list.appendChild(h('div', { class: 'muted sl-maps-empty' }, `Keine gespeicherten Karten in ${M.dir} – „Karte speichern“ legt eine an.`));
      if (st.sel && !sel()) st.sel = null;
      if (!st.sel) {
        // erste ladbare Karte vorwählen (nicht über choose() – das ruft renderList erneut auf)
        const first = M.list.find((m) => m.graph);
        if (first) {
          st.sel = first.name;
          st.pose = null;
          SL().requestPreview(first.name);
        }
        draw();
        update();
      }
      for (const m of M.list) {
        const d = new Date(m.t * 1000);
        const row = h(
          'button',
          { type: 'button', class: 'sl-map-row' + (m.name === st.sel ? ' sel' : '') + (m.graph ? '' : ' off'), onclick: () => choose(m.name), title: m.graph ? 'Vorschau anzeigen' : 'Ohne Posengraph (.posegraph/.data) – nur als Bild vorhanden, nicht ladbar' },
          h('span', { class: 'sl-map-name' }, m.name, m.name === M.current ? h('span', { class: 'badge' }, 'aktuell') : null),
          h('span', { class: 'sl-map-meta muted' }, `${d.toLocaleDateString('de-DE')} ${d.toLocaleTimeString('de-DE', { hour: '2-digit', minute: '2-digit' })} · ${(m.size / 1e6).toFixed(1)} MB${m.graph ? '' : ' · nicht ladbar'}`)
        );
        list.appendChild(row);
      }
    }
    function choose(name) {
      if (st.sel === name && SL().preview && SL().preview.name === name) return;
      st.sel = name;
      st.pose = null;
      SL().requestPreview(name);
      renderList();
      draw();
      update();
    }
    function update() {
      const m = sel();
      const busy = SL().status && SL().status.slam === 'busy';
      bLoad.disabled = !m || !m.graph || busy || (st.mode === 'pose' && !st.pose);
      bDel.disabled = !m;
      let t = '';
      if (!m) t = 'Karte in der Liste wählen.';
      else if (!m.graph) t = 'Diese Karte hat keinen Posengraph und kann nicht in slam_toolbox geladen werden.';
      else if (st.mode === 'pose') t = st.pose ? `Startpose: x ${st.pose[0].toFixed(2)} m · y ${st.pose[1].toFixed(2)} m · ${((st.pose[2] * 180) / Math.PI).toFixed(0)}°` : 'In der Vorschau klicken (Position) und ziehen (Blickrichtung des TMR).';
      else t = 'Der Roboter muss dort stehen (und so ausgerichtet sein), wo die Kartierung dieser Karte begonnen hat.';
      if (busy) t += ' – SLAM startet gerade neu, bitte warten.';
      info.textContent = t.replace(/([^.])$/, '$1.') + ' Die aktuelle Karte wird dabei verworfen; slam_toolbox kartiert auf der geladenen weiter.';
    }
    // Vorschau zeichnen (Karte eingepasst, Startpose als TMR-Umriss mit Pfeil)
    function draw() {
      if (!dlg) return;
      const dpr = window.devicePixelRatio || 1;
      const W = cv.clientWidth || 460,
        H = cv.clientHeight || 360;
      if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
        cv.width = Math.round(W * dpr);
        cv.height = Math.round(H * dpr);
      }
      const g = cv.getContext('2d');
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      g.fillStyle = `rgb(${P.slam.unk.join(',')})`;
      g.fillRect(0, 0, W, H);
      const pv = SL().preview;
      st.view = null;
      const msg = (t) => {
        g.fillStyle = '#666';
        g.font = '13px system-ui, sans-serif';
        g.textAlign = 'center';
        g.fillText(t, W / 2, H / 2);
      };
      if (!st.sel) return msg('Keine Karte gewählt');
      if (!pv || pv.name !== st.sel || pv.loading) return msg('Lade Vorschau …');
      if (pv.error) return msg('Keine Vorschau: ' + pv.error);
      const mw = pv.w * pv.res,
        mh = pv.h * pv.res,
        pad = 10;
      const s = Math.min((W - 2 * pad) / mw, (H - 2 * pad) / mh);
      const x0 = (W - mw * s) / 2,
        y0 = (H - mh * s) / 2;
      st.view = { s, x0, y0, pv };
      g.imageSmoothingEnabled = false;
      g.drawImage(gridCanvas(pv), x0, y0, mw * s, mh * s);
      // Ursprung des Kartenrahmens
      const P0 = toPx(0, 0);
      g.strokeStyle = 'rgba(25,182,174,0.9)';
      g.lineWidth = 1.5;
      g.beginPath();
      g.moveTo(P0[0], P0[1]);
      g.lineTo(P0[0] + 18, P0[1]);
      g.moveTo(P0[0], P0[1]);
      g.lineTo(P0[0], P0[1] - 18);
      g.stroke();
      if (st.mode === 'pose' && st.pose) {
        const [x, y, th] = st.pose,
          L = C.tmr.L,
          Wd = C.tmr.W,
          c = Math.cos(th),
          sn = Math.sin(th);
        const corner = (a, b) => toPx(x + c * a - sn * b, y + sn * a + c * b);
        g.fillStyle = 'rgba(25,182,174,0.25)';
        g.strokeStyle = '#19b6ae';
        g.lineWidth = 2;
        g.beginPath();
        [corner(L / 2, Wd / 2), corner(-L / 2, Wd / 2), corner(-L / 2, -Wd / 2), corner(L / 2, -Wd / 2)].forEach((q, i) => (i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])));
        g.closePath();
        g.fill();
        g.stroke();
        const a = toPx(x, y),
          b = toPx(x + c * L * 0.9, y + sn * L * 0.9);
        g.beginPath();
        g.moveTo(a[0], a[1]);
        g.lineTo(b[0], b[1]);
        g.stroke();
        g.beginPath();
        g.arc(b[0], b[1], 3.5, 0, 2 * Math.PI);
        g.fillStyle = '#19b6ae';
        g.fill();
      }
    }
    function toPx(x, y) {
      const v = st.view;
      return [v.x0 + (x - v.pv.ox) * v.s, v.y0 + (v.pv.oy + v.pv.h * v.pv.res - y) * v.s];
    }
    function toWorld(e) {
      const v = st.view,
        r = cv.getBoundingClientRect();
      const px = e.clientX - r.left,
        py = e.clientY - r.top;
      return [v.pv.ox + (px - v.x0) / v.s, v.pv.oy + v.pv.h * v.pv.res - (py - v.y0) / v.s];
    }
    cv.addEventListener('pointerdown', (e) => {
      if (st.mode !== 'pose' || !st.view) return;
      const [x, y] = toWorld(e);
      st.pose = [x, y, st.pose ? st.pose[2] : 0];
      st.drag = true;
      cv.setPointerCapture(e.pointerId);
      draw();
      update();
    });
    cv.addEventListener('pointermove', (e) => {
      if (!st.drag || !st.pose) return;
      const [x, y] = toWorld(e);
      if (Math.hypot(x - st.pose[0], y - st.pose[1]) > 0.1) st.pose[2] = Math.atan2(y - st.pose[1], x - st.pose[0]);
      draw();
      update();
    });
    cv.addEventListener('pointerup', () => (st.drag = false));
    function doLoad() {
      const m = sel();
      if (!m || !m.graph) return;
      SL().action('load', m.name, st.mode === 'pose' && st.pose ? { pose: st.pose.map((v) => +v.toFixed(4)) } : {});
      close();
    }
    function doDel() {
      const m = sel();
      if (!m || !confirm(`Karte „${m.name}“ auf dem Companion endgültig löschen (.pgm, .yaml, .posegraph, .data)?`)) return;
      SL().action('delete', m.name);
      st.sel = null;
    }
  }
  FD.on('slammaps', () => dlg && dlg._list());
  FD.on('slampreview', () => dlg && dlg._draw());
  /** Gespeicherte Karte (Vorschau) als Bild – gleiche Farben wie die 2D-Karte */
  function gridCanvas(m) {
    const c = document.createElement('canvas');
    c.width = m.w;
    c.height = m.h;
    const ctx = c.getContext('2d'),
      img = ctx.createImageData(m.w, m.h),
      d = img.data,
      Q = P.slam;
    for (let j = 0; j < m.h; j++)
      for (let i = 0; i < m.w; i++) {
        const v = m.data[j * m.w + i],
          o = ((m.h - 1 - j) * m.w + i) * 4,
          r = v < 0 ? Q.unk : v >= 50 ? Q.occ : Q.free;
        d[o] = r[0];
        d[o + 1] = r[1];
        d[o + 2] = r[2];
        d[o + 3] = 255;
      }
    ctx.putImageData(img, 0, 0);
    return c;
  }
  function exportPgm() {
    const m = SL().currentMap();
    if (!m) return FD.toast('Keine Karte vorhanden', 'warn');
    let out = `P2\n# MobileFR3DuoSim ${m.src === 'robot' ? 'SLAM-Karte realer TMR' : 'Karte Simulation'}, Auflösung ${m.res} m, Ursprung ${m.ox.toFixed(3)} ${m.oy.toFixed(3)}\n${m.w} ${m.h}\n255\n`;
    const rows = [];
    for (let j = m.h - 1; j >= 0; j--) {
      const r = [];
      for (let i = 0; i < m.w; i++) {
        const v = m.data[j * m.w + i];
        r.push(v < 0 ? 205 : Math.round(255 * (1 - v / 100)));
      }
      rows.push(r.join(' '));
    }
    FD.download(`karte_${m.src === 'robot' ? 'tmr' : FD.world.scenario}.pgm`, out + rows.join('\n') + '\n', 'image/x-portable-graymap');
  }
  function applyFloor() {
    if (!active) return;
    const want = V.floor ? (SL().mode() === 'sim' ? 'slam' : 'tmr') : null;
    if (want) {
      if (FD.view.mapMode !== want) {
        el.prevFloor = el.prevFloor || FD.view.mapMode;
        FD.view.setMapMode(want);
      }
    } else if (el.prevFloor) {
      FD.view.setMapMode(el.prevFloor);
      el.prevFloor = null;
    }
  }

  // ------------------------------------------------------------------
  // rechte Spalte: Kameras und Sensoren
  // ------------------------------------------------------------------
  const camEls = {};
  function buildRight(root) {
    const sl = SL();
    const grid = h('div', { class: 'sl-cams' });
    for (const id of sl.CAMS) {
      const cv = h('canvas', { class: 'sl-cam-cv' });
      const lbl = h('span', { class: 'sl-cam-lbl' });
      const chk = h('input', { type: 'checkbox', title: 'Kamera ein/aus' });
      chk.checked = !!sl.camsOn[id];
      chk.addEventListener('change', () => {
        sl.setCam(id, chk.checked);
        tile.classList.toggle('off', !chk.checked);
      });
      const tile = h(
        'div',
        { class: 'sl-cam' + (sl.camsOn[id] ? '' : ' off'), title: 'Klick: groß / klein', onclick: (e) => e.target !== chk && tile.classList.toggle('big') },
        cv,
        h('div', { class: 'sl-cam-bar' }, chk, h('b', null, sl.CAM_NAMES[id]), lbl)
      );
      camEls[id] = { cv, lbl, tile, chk };
      grid.appendChild(tile);
      new ResizeObserver(() => sizeCam(id)).observe(cv);
    }
    el.camNote = h('div', { class: 'f3-small muted' });
    root.appendChild(U.card('Kameras (4 × RealSense D455)', grid, el.camNote));
    el.sens = h('div', { class: 'kv f3-kv' });
    root.appendChild(U.card('Sensoren', el.sens));
    root.appendChild(
      U.card(
        'Legende',
        h(
          'div',
          { class: 'sl-legend' },
          ...[
            ['est', 'geschätzte Pose und Bahn (SLAM/AMCL)'],
            ['driven', 'wahre Pose und Bahn (nur Simulation)', true],
            ['faulty', 'Odometrie', true],
            ['scanF', 'Lidar vorne links (Scan + Sichtbereich)'],
            ['scanR', 'Lidar hinten rechts (Scan + Sichtbereich)'],
            ['planned', 'geplanter Pfad'],
            ['wp', 'Wegpunkte (Route)'],
            ['prot', 'Schutzfeld (Stopp)'],
            ['warn', 'Warnfeld (langsamer)'],
          ].map(([k, t, dash]) => h('div', null, h('span', { class: 'sl-sw' + (dash ? ' dash' : ''), 'data-c': k }), t))
        ),
        h('div', { class: 'f3-small muted' }, 'Karte: unbekannt grau, frei hell, belegt dunkel – wie in der MobileRobotSim.')
      )
    );
    el.log = h('div', { class: 'f3-small sl-log' });
    root.appendChild(U.card('Meldungen SLAM-Brücke', el.log));
    FD.on('slamcam', (id) => {
      if (!active || SL().mode() === 'sim') return;
      const c = SL().cam[id],
        e = camEls[id];
      if (!c || !e || !c.img) return;
      const g = e.cv.getContext('2d');
      g.drawImage(c.img, 0, 0, e.cv.width, e.cv.height);
    });
  }
  function sizeCam(id) {
    const e = camEls[id];
    const r = e.cv.getBoundingClientRect();
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.max(16, Math.round(r.width * dpr)),
      hh = Math.max(12, Math.round(r.width * 0.75 * dpr));
    if (e.cv.width !== w || e.cv.height !== hh) {
      e.cv.width = w;
      e.cv.height = hh;
    }
  }
  function legendColors() {
    document.querySelectorAll('.sl-sw').forEach((s) => (s.style.background = P[s.dataset.c]));
  }

  // ------------------------------------------------------------------
  // Bühne: 2D-Karte neben bzw. über der 3D-Ansicht
  // ------------------------------------------------------------------
  function buildStage() {
    const stage = document.querySelector('.stage');
    const cv = h('canvas', { class: 'sl-map-cv' });
    el.hud = h('div', { class: 'sl-hud' });
    el.map = h('div', { id: 'map2d', class: 'sl-map' }, cv, el.hud);
    el.map.style.display = 'none'; // erst beim Betreten des Reiters zeigen (layout())
    stage.appendChild(el.map);
    mv = new MapView(cv);
    bindMouse(cv);
    new ResizeObserver(() => active && layout()).observe(stage);
  }
  function layout() {
    const vp = document.getElementById('viewport');
    if (!active || V.view === '3d') {
      el.map.style.display = 'none';
      vp.style.marginLeft = '';
      FD.view.skipMain = false;
    } else {
      el.map.style.display = '';
      el.map.style.top = vp.offsetTop + 'px';
      el.map.style.height = vp.offsetHeight + 'px';
      el.map.style.width = V.view === 'split' ? '56%' : '100%';
      vp.style.marginLeft = V.view === 'split' ? '56%' : '';
      FD.view.skipMain = V.view === '2d';
    }
    if (el.view) el.view.set(V.view);
    setTimeout(() => FD.view.resize(), 0);
  }
  /** Kamerabilder der Simulation: die 3D-Szene rendert die sichtbaren Kacheln mit */
  function camTargets() {
    const sl = SL();
    if (!active || sl.mode() !== 'sim') return null;
    return sl.CAMS.filter((id) => sl.camsOn[id]).map((id) => ({ name: sl.CAM_VIEW[id], canvas: camEls[id].cv }));
  }

  // ------------------------------------------------------------------
  // Registrierung
  // ------------------------------------------------------------------
  U.register('nav-slam', {
    group: 'nav',
    title: 'SLAM & Zwilling',
    build(pane) {
      pane.classList.add('f3', 'sl');
      setPalette();
      buildLeft(pane);
      const right = document.getElementById('slamPanel');
      right.classList.add('f3', 'sl');
      buildRight(right);
      buildStage();
      legendColors();
      FD.on('theme', () => {
        setPalette();
        legendColors();
      });
      FD.on('twin', () => {
        const TW = FD.twin;
        el.conBtn.textContent = TW.connected ? 'Trennen' : TW.ws ? 'Abbrechen' : 'Verbinden';
        if (TW.connected) el.urlIn.value = TW.url;
        el.mode.set(SL().mode());
        applyFloor();
      });
    },
    enter() {
      active = true;
      layout();
      SL().setCamsVisible(true);
      applyFloor();
    },
    leave() {
      if (el.prevFloor) {
        FD.view.setMapMode(el.prevFloor);
        el.prevFloor = null;
      }
      active = false;
      layout();
      FD.view.camOut = null;
      SL().setCamsVisible(false);
    },
    update() {
      const sl = SL(),
        TW = FD.twin,
        Sm = S();
      const mode = sl.mode();
      el.mode.set(mode);
      // Verbindung, Totmann
      const en = TW.enable();
      const twin = TW.active();
      el.dead.style.display = mode === 'twin' ? '' : 'none';
      el.dead.className = 'f3-dead' + (en ? ' on' : '') + (twin ? ' twin' : '');
      el.dead.textContent = en ? (twin ? 'FREIGABE – Simulation und Roboter fahren' : 'Totmann gedrückt') : 'Totmann: Shift oder RB halten – Simulation und Roboter stehen';
      const f = (x, d) => (x == null || !Number.isFinite(x) ? '–' : x.toFixed(d));
      let k = `<b>Zwilling</b><span class="${TW.connected ? 'ok' : 'muted'}">${TW.status || 'nur Simulation'}${TW.connected ? ` · ${TW.stateAge < 0.5 ? 'Daten aktuell' : f(TW.stateAge, 1) + ' s alt'}` : ''}</span>`;
      if (mode !== 'sim') {
        k += `<b>SLAM-Brücke</b><span class="${sl.connected ? 'ok' : 'warn'}">${sl.state || '–'}${sl.connected ? ' · ' + sl.url().replace('ws://', '') : ''}${sl.robotPose() ? ' · Pose aktuell' : sl.connected ? ' · keine Pose' : ''}</span>`;
        const msg = sl.msgs[0] || TW.msgs[0];
        if (msg) k += `<b>Meldung</b><span class="f3-ell ${msg.level === 'info' ? 'muted' : msg.level === 'warn' ? 'warn' : 'err'}" title="${msg.msg.replace(/"/g, '&quot;')}">${msg.t} ${msg.msg}</span>`;
      }
      el.con.innerHTML = k;
      el.base.innerHTML = `<b>Pose</b><span>${f(Sm.base.x, 2)} | ${f(Sm.base.y, 2)} m · ${f(Sm.base.th * R2D, 0)}°</span><b>v</b><span>${f(Sm.vel.vx, 2)} | ${f(Sm.vel.vy, 2)} m/s · ${f(Sm.vel.w * R2D, 0)}°/s</span>`;
      el.vSl.set(Sm.vScale);
      // Schutz-/Warnfeld: Schalter zeigt den wirksamen Zustand (am Roboter den gemeldeten)
      {
        const sf = Sm.safety,
          ext = sf.ext;
        const robot = mode !== 'sim';
        const on = robot ? !!(ext && ext.on) : sf.enabled;
        const avail = !robot || !!(ext && ext.avail !== false);
        if (document.activeElement !== el.safety.input) el.safety.input.checked = on;
        el.safety.input.disabled = !avail;
        const txt = robot && !ext ? 'keine Meldung vom Roboter' : !avail ? 'am Roboter nicht eingerichtet (scan_safety:=false)' : on ? '' : robot ? 'AUS am Roboter – Browser und Gamepad' : 'aus (Simulation)';
        el.safetyInfo.className = 'f3-small ' + (on || !avail ? 'muted' : 'warn');
        if (el.safetyInfo.textContent !== txt) el.safetyInfo.textContent = txt;
      }
      // Route
      const N = FD.nav,
        RT = N.route;
      const rtxt = N.active() ? `${RT.running ? `P${RT.cur + 1}/${RT.pts.length}` : (N.goal && N.goal.name) || 'Ziel'} · ${N.state === 'rotate' ? 'richtet aus' : 'fährt'}${twin && !en ? ' · Totmann!' : ''}` : N.msg || (RT.pts.length ? `${RT.pts.length} Punkt${RT.pts.length > 1 ? 'e' : ''}` : '');
      el.rinfo.className = 'f3-small f3-rinfo ' + (N.state === 'fail' ? 'err' : 'muted');
      if (el.rinfo.textContent !== rtxt) el.rinfo.textContent = el.rinfo.title = rtxt;
      // SLAM
      el.simSlam.style.display = mode === 'sim' ? '' : 'none';
      el.robSlam.style.display = mode === 'sim' ? 'none' : '';
      el.mapOn.input.checked = FD.mapping.on;
      el.mapSrc.set(FD.mapping.src);
      const st = sl.status;
      if (mode === 'sim') {
        const m = sl.currentMap();
        let known = 0;
        if (m) for (let i = 0; i < m.data.length; i += 7) known += m.data[i] >= 0 ? 7 : 0;
        const e = sl.estPose();
        el.slamInfo.innerHTML = `<b>Karte</b><span>${m ? `${f((known * m.res * m.res), 1)} m² erkundet` : 'leer'}</span>` + (e && FD.mapping.src !== 'truth' ? `<b>Posefehler</b><span class="mono">${f(Math.hypot(e.x - Sm.base.x, e.y - Sm.base.y) * 1000, 0)} mm · ${f(FD.wrapPi(e.th - Sm.base.th) * R2D, 1)}°</span>` : '');
      } else {
        el.pauseBtn.textContent = st && st.slam === 'paused' ? '▶ Weiter' : '⏸ Pause';
        el.slamInfo.innerHTML = st
          ? `<b>Zustand</b><span>${{ mapping: 'kartiert', paused: 'pausiert', no_map: 'noch keine Karte', off: 'aus', waiting: 'wartet auf Scans', busy: 'startet neu / lädt …' }[st.slam] || st.slam || '–'}${st.msg ? ' · ' + st.msg : ''}</span>` +
            (st.mapName ? `<b>Kartenname</b><span title="geladen bzw. zuletzt gespeichert – Wegpunkte gehören zu dieser Karte">${esc(st.mapName)}</span>` : '') +
            (st.map ? `<b>Karte</b><span>${st.map.w} × ${st.map.h} · ${f(st.map.res * 100, 0)} cm · ${f(st.map.age, 0)} s alt</span>` : '')
          : `<b>Zustand</b><span class="muted">${sl.connected ? 'warte auf Status …' : 'nicht verbunden'}</span>`;
      }
      // Sensoren
      let s = '';
      const lidHz = (id) => (mode === 'sim' ? f(Sm.scan.hz, 0) + ' Hz (Sim)' : st && st.lidars && st.lidars[id] ? `${f(st.lidars[id].hz, 1)} Hz${st.lidars[id].n != null ? ' · ' + st.lidars[id].n + ' Pkt.' : ''}` : '–');
      s += `<b>Lidar vorne</b><span>${sl.lidars.front ? lidHz('front') : '<span class="muted">aus</span>'}</span>`;
      s += `<b>Lidar hinten</b><span>${sl.lidars.rear ? lidHz('rear') : '<span class="muted">aus</span>'}</span>`;
      if (mode !== 'sim' && st && st.scanHz != null) s += `<b>Fusion</b><span>${f(st.scanHz, 1)} Hz → slam_toolbox</span>`;
      s += `<b>IMU</b><span title="Verlauf im Scope: „IMU Drehrate“ bzw. „IMU Beschleunigung“">${mode === 'sim' ? '50 Hz (Sim, ideal) · Scope' : st && st.imu ? `${f(st.imu.hz, 0)} Hz · olixSense X1 · Scope` : '<span class="muted">–</span>'}</span>`;
      el.sens.innerHTML = s;
      for (const id of sl.CAMS) {
        const e = camEls[id],
          c = sl.cam[id];
        const on = sl.camsOn[id];
        e.lbl.textContent = !on ? 'aus' : mode === 'sim' ? FD.view.camHz + ' Hz' : c && performance.now() - c.t < 3000 ? f(c.hz, 1) + ' Hz' : 'kein Bild';
        if (mode !== 'sim' && on && (!c || performance.now() - c.t > 3000)) {
          const g = e.cv.getContext('2d');
          g.fillStyle = '#2a2b2f';
          g.fillRect(0, 0, e.cv.width, e.cv.height);
        }
      }
      el.camNote.textContent = mode === 'sim' ? 'Simulation: aus der 3D-Szene gerendert (Montage nach tmrv0_2.xacro).' : 'Roboter: JPEG über twin_slam (≈ 5 Hz, 320 px) – nur Anzeige.';
      // Meldungen
      el.log.innerHTML = sl.msgs.slice(0, 6).map((m) => `<div class="${m.level === 'info' ? 'muted' : m.level === 'warn' ? 'warn' : 'err'}">${m.t} ${m.msg.replace(/</g, '&lt;')}</div>`).join('') || '<div class="muted">–</div>';
      applyFloor();
    },
  });

  // Karte zeichnen (bis 30 Hz) und Kameraziele der 3D-Szene setzen
  let drawT = 0;
  FD.on('frame', () => {
    if (!active) return;
    FD.view.camOut = camTargets();
    const now = performance.now();
    if (now - drawT < 33 || V.view === '3d') return;
    drawT = now;
    draw();
  });
})();

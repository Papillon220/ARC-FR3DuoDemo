/* MobileFR3DuoSim – SLAM & Karte: geschätzte Karte, Pose, Lidar-Scans und Kamerabilder aus der Simulation oder vom
 * realen TMR (ROS-2-Node twin_slam auf dem Companion-PC, ros2/tmr_twin). SLAM läuft am Roboter (slam_toolbox auf der
 * fusionierten Messung beider nanoScan3) – der Browser zeigt nur das Ergebnis.
 *
 * Betriebsarten (Reiter „SLAM & Karte“, gemeinsam mit „FR3 Control“, js/twin.js):
 *   'sim'    – nur Simulation: Kartierung im Browser (FD.mapping, Pose aus AMCL/Odometrie/wahrer Pose)
 *   'shadow' – Schatten: Karte, Pose, Scans und Kamerabilder des Roboters anzeigen (nur lesen)
 *   'twin'   – Zwilling: zusätzlich Fahrbefehle/Wegpunkte an Simulation und Roboter (Totmann Shift/RB, js/twin.js)
 * Mit SLAM-Pose steht die Basis der Simulation im Kartenrahmen des Roboters: Pose = (Karte → Odometrie) ∘ Odometrie.
 *
 * Protokoll SLAM-Brücke (WebSocket, JSON-Textrahmen, Port 9091 = Port von twin_node + 1):
 *   Browser → Roboter  {t:'hello', v:1, client}
 *                      {t:'lidars', front:bool, rear:bool}             Lidare für SLAM (Scan-Fusion am Roboter)
 *                      {t:'cams', on:['front','rear','left','right'], w, hz}   Kamerabilder anfordern (nur Anzeige)
 *                      {t:'slam', action:'pause'|'resume'|'save'|'reset'|'load'|'delete', name?, pose?:[x, y, θ]}
 *                                     load: gespeicherten Posengraph laden (pose = Startpose im Kartenrahmen, sonst am
 *                                     ersten Knoten der Karte), danach wird darauf weiterkartiert
 *                      {t:'maps'}                                      Liste der gespeicherten Karten (~/maps) anfordern
 *                      {t:'map_preview', name}                         gespeicherte Karte als Vorschau anfordern
 *   Roboter → Browser  {t:'map', res, w, h, ox, oy, z:true|false, data:base64}   Belegungskarte int8 (−1 unbekannt,
 *                                                                    0…100 belegt in %), zeilenweise ab (ox, oy), zlib
 *                      {t:'pose', mo:[x, y, θ], odom:[x, y, θ]}         Karte → Odometrie (SLAM) und Odometrie, 20 Hz
 *                      {t:'scan', front:[x, y, …], rear:[…]}            Scanpunkte im TMR-KS in cm, 10 Hz
 *                      {t:'cam', id, w, h, jpg:base64}                   Kamerabild (JPEG)
 *                      {t:'imu', s:[[t, ωx, ωy, ωz, ax, ay, az, ωz_odom|null], …]}   IMU (olixSense X1) im TMR-KS,
 *                                     50 Hz gemittelt, alle 0,1 s gebündelt; t in s (Uhr des Companion), ω in rad/s,
 *                                     a in m/s² (spezifische Kraft, im Stand a_z ≈ +g), ωz_odom = Gierrate der Odometrie
 *                                     – Anzeige im Scope (Signale „IMU Drehrate“/„IMU Beschleunigung“, SL.imu)
 *                      {t:'status', slam, lidars:{front:{on, hz}, rear}, cams:{front:hz, …}, map:{w, h, res, age}, msg,
 *                                     imu:{hz, frame}|null}
 *                      {t:'log', level:'info'|'warn'|'error', msg}
 *                      {t:'reset'}                                      Karte verworfen („Neu beginnen“) – Karte und Bahnen leeren
 *                      {t:'maps', dir, list:[{name, t, size, graph, image, res}], current}   gespeicherte Karten
 *                      {t:'map_preview', name, res, w, h, ox, oy, z, data, graph | error}   wie {t:'map'}
 *                      {t:'loaded', name}                               Karte geladen
 *                      status.mapName = zuletzt geladene/gespeicherte Karte (Wegpunkte werden je Karte gespeichert)
 */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const W = FD.world;

  const CAMS = ['front', 'rear', 'left', 'right'];
  const SL = (FD.slam = {
    CAMS,
    CAM_NAMES: { front: 'vorne', rear: 'hinten', left: 'links', right: 'rechts' },
    // Kamera → Ansicht der 3D-Szene (view3d robotCam)
    CAM_VIEW: { front: 'front', rear: 'heck', left: 'links', right: 'rechts' },
    port: FD.store.get('slamPort', 9091),
    ws: null,
    connected: false,
    status: null, // letzte Statusmeldung des Roboters
    statusT: 0,
    msgs: [],
    map: null, // { res, w, h, ox, oy, data: Int8Array, version, t, src: 'sim'|'robot' }
    mo: null, // Karte → Odometrie (Roboter)
    moT: 0,
    odom: null,
    scan: null, // { front: Float32Array [x, y, …] im TMR-KS (m), rear, t }
    cam: {}, // id → { img, t, n, hz }
    lidars: Object.assign({ front: true, rear: true }, FD.store.get('slamLidars', {})),
    camsOn: Object.assign({ front: true, rear: true, left: true, right: true }, FD.store.get('slamCams', {})),
    cfg: Object.assign({ unknownFree: false }, FD.store.get('slamCfg', {})),
    trail: [], // geschätzte Bahn [[x, y], …]
    trailTrue: [], // wahre Bahn (nur Simulation)
    trailOdom: [], // Odometrie (Simulation) bzw. Bahn ohne SLAM-Korrektur (Roboter)
    imu: [], // IMU vom Roboter fürs Scope: { t (Simulationszeit), imu: [ωx, ωy, ωz, ax, ay, az, ωz_odom] }
    imuT: 0, // Empfangszeit der letzten IMU-Nachricht (performance.now)
  });
  const T = () => FD.twin;

  // ---------------- Betriebsart ----------------
  /** 'sim' | 'shadow' | 'twin' – folgt der Verbindung des Zwillings (js/twin.js) */
  SL.mode = () => (T() && T().connected ? T().mode : 'sim');
  /** Roboter verbunden und SLAM-Pose aktuell (≤ 2 s) */
  SL.robotPose = () => SL.mode() !== 'sim' && SL.connected && !!SL.mo && performance.now() - SL.moT < 2000;
  SL.setMode = function (m) {
    const TW = T();
    if (m === 'sim') {
      if (TW.connected || TW.ws) TW.disconnect();
      SL.disconnect();
      return;
    }
    TW.setMode(m);
    if (!TW.connected && !TW.ws) TW.connect();
    else if (TW.connected && !SL.ws) SL.connect();
  };

  /** Pose im Kartenrahmen aus der Odometrie des Roboters (für js/twin.js applyBase) – null ohne aktuelle SLAM-Pose */
  SL.mapPose = function (odom) {
    if (!SL.robotPose() || !odom) return null;
    const [mx, my, mth] = SL.mo;
    const c = Math.cos(mth),
      s = Math.sin(mth);
    return { x: mx + c * odom[0] - s * odom[1], y: my + s * odom[0] + c * odom[1], th: FD.wrapPi(mth + odom[2]) };
  };

  /** Geschätzte Pose für die Anzeige: Roboter = SLAM-Pose (Basis der Simulation), Simulation = Pose der Kartierung */
  SL.estPose = function () {
    if (SL.mode() !== 'sim') return SL.robotPose() ? FD.sim.base : null;
    return FD.loc.pose(FD.mapping.src);
  };

  // ---------------- Verbindung zur SLAM-Brücke ----------------
  SL.url = function () {
    try {
      const u = new URL(T().url);
      return `ws://${u.hostname}:${SL.port}`;
    } catch (e) {
      return `ws://localhost:${SL.port}`;
    }
  };
  function send(m) {
    if (SL.ws && SL.ws.readyState === 1) SL.ws.send(JSON.stringify(m));
  }
  SL.send = send;
  function note(level, msg) {
    SL.msgs.unshift({ level, msg, t: new Date().toLocaleTimeString('de-DE') });
    SL.msgs.length = Math.min(SL.msgs.length, 30);
    if (level !== 'info') FD.toast('SLAM: ' + msg, level === 'error' ? 'err' : 'warn');
  }
  SL.connect = function () {
    if (SL.ws) return;
    let ws;
    try {
      ws = new WebSocket(SL.url());
    } catch (e) {
      SL.state = 'Adresse ungültig';
      return;
    }
    SL.ws = ws;
    SL.state = 'verbinde …';
    ws.onopen = () => {
      SL.connected = true;
      SL.state = 'verbunden';
      SL.trail = [];
      SL.trailOdom = [];
      SL.imu = [];
      send({ t: 'hello', v: 1, client: 'MobileFR3DuoSim ' + FD.VERSION });
      sendLidars();
      sendCams();
      note('info', 'SLAM-Brücke verbunden: ' + SL.url());
      FD.emit('slam');
    };
    ws.onmessage = (ev) => {
      let m;
      try {
        m = JSON.parse(ev.data);
      } catch (e) {
        return;
      }
      onMessage(m);
    };
    ws.onclose = () => {
      const was = SL.connected;
      SL.ws = null;
      SL.connected = false;
      SL.mo = null;
      SL.state = was ? 'getrennt' : 'nicht erreichbar (twin_slam gestartet?)';
      if (was) note('warn', 'SLAM-Brücke getrennt');
      if (SL.map && SL.map.src === 'robot' && SL.mode() === 'sim') SL.map = null;
      FD.emit('slam');
    };
  };
  SL.disconnect = function () {
    if (SL.ws) SL.ws.close();
  };
  // automatisch verbinden, solange der Zwilling verbunden ist (alle 5 s neu versuchen)
  let retryT = 0;
  function autoConnect() {
    const TW = T();
    if (!TW) return;
    if (!TW.connected) {
      if (SL.ws) SL.disconnect();
      return;
    }
    if (SL.ws || performance.now() - retryT < 5000) return;
    retryT = performance.now();
    SL.connect();
  }
  FD.on('twin', () => {
    retryT = 0;
    autoConnect();
    routeFrame();
  });

  function onMessage(m) {
    if (m.t === 'pose') {
      if (Array.isArray(m.mo) && m.mo.length === 3) {
        SL.mo = m.mo;
        SL.moT = performance.now();
      }
      if (Array.isArray(m.odom)) SL.odom = m.odom;
    } else if (m.t === 'imu' && Array.isArray(m.s) && m.s.length) {
      // Uhr des Companion → Simulationszeit: das neueste Sample gilt als „jetzt“ (Bündel alle 0,1 s → ≤ 0,1 s Versatz)
      const b = SL.imu,
        off = FD.sim.t - m.s[m.s.length - 1][0];
      if (b.length && b[b.length - 1].t > FD.sim.t) b.length = 0; // Simulation zurückgesetzt
      for (const r of m.s) if (Array.isArray(r) && r.length >= 7) b.push({ t: Math.max(r[0] + off, b.length ? b[b.length - 1].t : -Infinity), imu: r.slice(1) });
      if (b.length > 4000) b.splice(0, b.length - 3500); // ≤ 50 Hz → > 60 s
      SL.imuT = performance.now();
    } else if (m.t === 'scan') {
      SL.scan = { front: m.front ? Float32Array.from(m.front, (v) => v / 100) : null, rear: m.rear ? Float32Array.from(m.rear, (v) => v / 100) : null, t: performance.now() };
    } else if (m.t === 'map') decodeMap(m);
    else if (m.t === 'reset') {
      // Roboter hat die Karte verworfen: alte Karte und Bahnen sofort weg (die neue kommt mit den nächsten Scans)
      if (SL.map && SL.map.src === 'robot') SL.map = null;
      SL.clearTrails();
      FD.emit('slam');
    }
    else if (m.t === 'cam' && CAMS.includes(m.id) && m.jpg) decodeCam(m);
    else if (m.t === 'maps') {
      SL.maps = m;
      FD.emit('slammaps');
    } else if (m.t === 'map_preview') decodePreview(m);
    else if (m.t === 'loaded') {
      SL.mapName = m.name || '';
      routeFrame();
      FD.emit('slammaps');
    } else if (m.t === 'status') {
      SL.status = m;
      SL.statusT = performance.now();
      if ((m.mapName || '') !== SL.mapName) {
        SL.mapName = m.mapName || '';
        routeFrame();
      }
    } else if (m.t === 'log') note(m.level || 'info', m.msg || '');
  }
  function b64bytes(s) {
    const bin = atob(s);
    const u = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
    return u;
  }
  async function gridBytes(m) {
    let bytes = b64bytes(m.data || '');
    if (m.z) {
      if (typeof DecompressionStream === 'undefined') {
        note('error', 'Browser kann die Karte nicht entpacken (DecompressionStream fehlt)');
        return null;
      }
      const ds = new DecompressionStream('deflate');
      bytes = new Uint8Array(await new Response(new Blob([bytes]).stream().pipeThrough(ds)).arrayBuffer());
    }
    return bytes.length === m.w * m.h ? bytes : null;
  }
  let mapSeq = 0;
  async function decodeMap(m) {
    const seq = ++mapSeq;
    const bytes = await gridBytes(m);
    if (seq !== mapSeq || !bytes) return;
    SL.map = { res: m.res, w: m.w, h: m.h, ox: m.ox, oy: m.oy, data: new Int8Array(bytes.buffer, bytes.byteOffset, bytes.length), version: (SL.map ? SL.map.version : 0) + 1, t: performance.now(), src: 'robot' };
    SL.grid = null; // Planungsraster neu aufbauen
    FD.emit('slammap');
  }
  // Vorschau einer gespeicherten Karte (Ladedialog)
  let prevSeq = 0;
  async function decodePreview(m) {
    const seq = ++prevSeq;
    if (m.error) {
      SL.preview = { name: m.name, error: m.error };
      return FD.emit('slampreview');
    }
    const bytes = await gridBytes(m);
    if (seq !== prevSeq) return;
    SL.preview = bytes
      ? { name: m.name, res: m.res, w: m.w, h: m.h, ox: m.ox, oy: m.oy, graph: m.graph, data: new Int8Array(bytes.buffer, bytes.byteOffset, bytes.length) }
      : { name: m.name, error: 'Vorschau beschädigt' };
    FD.emit('slampreview');
  }
  SL.maps = null; // {dir, list, current} – gespeicherte Karten auf dem Companion
  SL.preview = null;
  SL.mapName = '';
  SL.requestMaps = () => SL.connected && send({ t: 'maps' });
  SL.requestPreview = (name) => {
    SL.preview = { name, loading: true };
    if (SL.connected) send({ t: 'map_preview', name });
  };
  function decodeCam(m) {
    const blob = new Blob([b64bytes(m.jpg)], { type: 'image/jpeg' });
    createImageBitmap(blob)
      .then((img) => {
        const c = SL.cam[m.id] || (SL.cam[m.id] = { n: 0, hz: 0, t0: performance.now() });
        if (c.img && c.img.close) c.img.close();
        c.img = img;
        c.t = performance.now();
        c.n++;
        FD.emit('slamcam', m.id);
      })
      .catch(() => {});
  }
  function sendLidars() {
    send({ t: 'lidars', front: !!SL.lidars.front, rear: !!SL.lidars.rear });
  }
  function sendCams() {
    send({ t: 'cams', on: CAMS.filter((k) => SL.camsOn[k] && SL.camsVisible), w: 320, hz: 5 });
  }
  SL.camsVisible = false; // Reiter sichtbar → Bilder anfordern (sonst keine Last auf dem Companion)
  SL.setCamsVisible = (v) => {
    if (SL.camsVisible === v) return;
    SL.camsVisible = v;
    sendCams();
  };
  SL.setLidar = function (id, on) {
    SL.lidars[id] = on;
    FD.store.set('slamLidars', SL.lidars);
    FD.mapping.use = [!!SL.lidars.front, !!SL.lidars.rear];
    sendLidars();
  };
  FD.mapping.use = [!!SL.lidars.front, !!SL.lidars.rear];
  SL.setCam = function (id, on) {
    SL.camsOn[id] = on;
    FD.store.set('slamCams', SL.camsOn);
    sendCams();
  };
  SL.setCfg = function (k, v) {
    SL.cfg[k] = v;
    FD.store.set('slamCfg', SL.cfg);
    SL.grid = null;
  };
  SL.action = function (action, name, extra) {
    if (!SL.connected) return FD.toast('SLAM-Brücke nicht verbunden', 'warn');
    if (action === 'save') SL.savingName = name; // Wegpunkte gehen auf die gespeicherte Karte über (routeFrame)
    send(Object.assign({ t: 'slam', action, name }, extra || {}));
  };

  // ---------------- Karte der Simulation (Kartierung im Browser) ----------------
  let simVer = -1,
    simT = 0;
  function simMap() {
    const M = FD.mapping,
      g = W.grid;
    if (!M.lo || !g || M.lo.length !== g.nx * g.ny) return null;
    const now = performance.now();
    if (SL.map && SL.map.src === 'sim' && (M.version === simVer || now - simT < 250)) return SL.map;
    simVer = M.version;
    simT = now;
    const n = g.nx * g.ny;
    const data = SL.map && SL.map.src === 'sim' && SL.map.data.length === n ? SL.map.data : new Int8Array(n);
    for (let k = 0; k < n; k++) {
      const l = M.lo[k];
      data[k] = l === 0 ? -1 : Math.round(100 * (1 - 1 / (1 + Math.exp(l))));
    }
    SL.map = { res: g.res, w: g.nx, h: g.ny, ox: g.ox, oy: g.oy, data, version: (SL.map ? SL.map.version : 0) + 1, t: now, src: 'sim', lo: M.lo };
    return SL.map;
  }
  /** Aktuelle Karte je Betriebsart (Simulation: aus FD.mapping, Roboter: zuletzt empfangene SLAM-Karte) */
  SL.currentMap = function () {
    if (SL.mode() === 'sim') return simMap();
    return SL.map && SL.map.src === 'robot' ? SL.map : null;
  };

  // ---------------- Planungsraster aus der SLAM-Karte (Roboter) ----------------
  /** Raster im Format von W.grid (Auflösung W.RES, Felder nav, scan, dNav, dScan) für js/nav.js (opts.grid);
   *  belegt = Wert ≥ 65 %, unbekannt gesperrt (außer cfg.unknownFree) */
  SL.planGrid = function () {
    const m = SL.map;
    if (!m || m.src !== 'robot') return null;
    if (SL.grid && SL.grid.version === m.version) return SL.grid;
    const R = W.RES;
    const nx = Math.max(1, Math.round((m.w * m.res) / R)),
      ny = Math.max(1, Math.round((m.h * m.res) / R));
    const nav = new Uint8Array(nx * ny),
      scan = new Uint8Array(nx * ny);
    for (let j = 0; j < ny; j++) {
      const mj = Math.min(m.h - 1, Math.floor(((j + 0.5) * R) / m.res));
      for (let i = 0; i < nx; i++) {
        const mi = Math.min(m.w - 1, Math.floor(((i + 0.5) * R) / m.res));
        const v = m.data[mj * m.w + mi];
        const occ = v >= 65;
        scan[j * nx + i] = occ ? 1 : 0;
        nav[j * nx + i] = occ || (v < 0 && !SL.cfg.unknownFree) ? 1 : 0;
      }
    }
    SL.grid = { nx, ny, ox: m.ox, oy: m.oy, res: R, nav, scan, dNav: W.distanceField(nav, nx, ny), dScan: W.distanceField(scan, nx, ny), version: m.version };
    return SL.grid;
  };
  /** Planungsraster für eine Fahrt ab pose: wie planGrid, aber die Fläche unter und um den Roboter gilt als frei –
   *  die Lidare sehen sie nicht (unbekannt), sonst fände A* keinen Weg aus der Startzelle */
  SL.planGridAt = function (pose) {
    const g0 = SL.planGrid();
    if (!g0 || !pose) return g0;
    const nav = g0.nav.slice();
    const rad = Math.hypot(C.tmr.L, C.tmr.W) / 2 + 0.15;
    const r = Math.ceil(rad / g0.res);
    const ci = Math.floor((pose.x - g0.ox) / g0.res),
      cj = Math.floor((pose.y - g0.oy) / g0.res);
    for (let j = cj - r; j <= cj + r; j++)
      for (let i = ci - r; i <= ci + r; i++) {
        if (i < 0 || j < 0 || i >= g0.nx || j >= g0.ny || (i - ci) ** 2 + (j - cj) ** 2 > r * r) continue;
        const id = j * g0.nx + i;
        if (!g0.scan[id]) nav[id] = 0; // belegte Zellen bleiben belegt
      }
    return Object.assign({}, g0, { nav, dNav: W.distanceField(nav, g0.nx, g0.ny) });
  };
  /** Fahroptionen ergänzen: im Schatten/Zwilling mit SLAM-Pose plant die Navigation auf der Karte des Roboters */
  SL.navOpts = function (o) {
    o = o || {};
    if (SL.mode() !== 'sim') {
      if (!SL.robotPose()) return Object.assign(o, { noSlam: true });
      const g = SL.planGridAt(FD.sim.base);
      if (g) o.grid = g;
      o.src = 'truth'; // Basis der Simulation = SLAM-Pose
    }
    return o;
  };

  // Wegpunkte: mit SLAM-Brücke eigener Satz im Kartenrahmen des Roboters – je gespeicherter/geladener Karte, damit
  // nach dem Laden einer Karte auch ihre Wegpunkte wieder da sind –, sonst je Szenario (wie bisher)
  function routeFrame() {
    const N = FD.nav;
    const key = SL.mode() !== 'sim' && SL.connected ? 'route:tmr-map' + (SL.mapName ? ':' + SL.mapName : '') : null;
    const old = N.routeKeyOverride || null;
    if (old === key) return;
    if (key && old && old.startsWith('route:tmr-map') && SL.mapName && SL.mapName === SL.savingName) {
      // gerade gespeichert: gleiche Karte, gleicher Rahmen – die aktuellen Wegpunkte gehören jetzt zu ihr (keine
      // laufende Fahrt abbrechen)
      SL.savingName = null;
      N.routeKeyOverride = key;
      N.routeChanged();
      return;
    }
    if (N.active() || N.route.running) N.cancel();
    N.routeKeyOverride = key;
    N.routeLoad();
    FD.emit('route');
  }

  // ---------------- Bahnen ----------------
  function pushTrail(arr, p, max) {
    const l = arr[arr.length - 1];
    if (l && Math.hypot(p.x - l[0], p.y - l[1]) < 0.04) return;
    arr.push([p.x, p.y]);
    if (arr.length > max) arr.splice(0, arr.length - max);
  }
  SL.clearTrails = () => {
    SL.trail = [];
    SL.trailTrue = [];
    SL.trailOdom = [];
  };
  let prevMode = null;
  FD.on('frame', () => {
    autoConnect();
    const mode = SL.mode();
    if (mode !== prevMode) {
      if (prevMode !== null && (prevMode === 'sim') !== (mode === 'sim')) {
        SL.clearTrails();
        if (mode === 'sim' && SL.map && SL.map.src === 'robot') SL.map = null;
      }
      prevMode = mode;
    }
    routeFrame();
    const S = FD.sim;
    // Fahrt auf der SLAM-Karte des Roboters ohne aktuelle SLAM-Pose (Brücke getrennt, slam_toolbox steht): abbrechen
    const N = FD.nav;
    if (N.grid && N.active() && mode !== 'sim' && !SL.robotPose()) {
      N.cancel();
      N.state = 'fail';
      N.msg = 'SLAM-Pose verloren';
      note('error', 'Fahrt abgebrochen – keine aktuelle SLAM-Pose vom Roboter');
    }
    if (mode === 'sim') {
      if (FD.mapping.on || FD.loc.on) pushTrail(SL.trail, FD.loc.pose(FD.mapping.on ? FD.mapping.src : 'amcl'), 4000);
      pushTrail(SL.trailTrue, S.base, 4000);
      pushTrail(SL.trailOdom, S.odom, 4000);
    } else if (SL.robotPose()) {
      pushTrail(SL.trail, S.base, 4000);
      if (SL.odom) {
        // Odometrie ohne SLAM-Korrektur: am Bahnanfang an die SLAM-Pose gehängt
        if (!SL.odom0) SL.odom0 = { o: SL.odom.slice(), b: { x: S.base.x, y: S.base.y, th: S.base.th } };
        const { o, b } = SL.odom0;
        const c0 = Math.cos(b.th - o[2]),
          s0 = Math.sin(b.th - o[2]);
        const dx = SL.odom[0] - o[0],
          dy = SL.odom[1] - o[1];
        pushTrail(SL.trailOdom, { x: b.x + c0 * dx - s0 * dy, y: b.y + s0 * dx + c0 * dy }, 4000);
      }
    }
    if (!SL.trailOdom.length) SL.odom0 = null;
    // Bildrate der Kameras
    const now = performance.now();
    for (const id of CAMS) {
      const c = SL.cam[id];
      if (!c) continue;
      if (now - c.t0 > 1000) {
        c.hz = (c.n * 1000) / (now - c.t0);
        c.n = 0;
        c.t0 = now;
      }
    }
  });

  /** Lidar-Montage im TMR-KS (für Sichtbereiche in der 2D-Karte) */
  SL.lidarMounts = () => C.lidar.map((L, i) => ({ id: i ? 'rear' : 'front', x: L.x, y: L.y, yaw: L.yaw, fov: C.lidarFov }));
})();

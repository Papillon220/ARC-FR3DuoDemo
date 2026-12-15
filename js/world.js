/* MobileFR3DuoSim – Umgebungen: Hindernisse, Tische, Regale, Ladestation, Objekte, Belegungskarten, Strahlverfolgung */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const W = (FD.world = { obstacles: [], surfaces: [], places: {}, objects: [], segs: [], scenario: null });

  const RES = 0.05; // Kartenauflösung [m]
  W.RES = RES;
  const LIDAR_Z = C.lidar[0].z;

  // Farben der Umgebung (neutral, damit der Roboter hervortritt)
  const COL = { wall: 0xe9e7e2, table: 0xb08a5a, tableTop: 0xd9c3a0, leg: 0x6d6f73, shelf: 0x5f7fa6, board: 0xc9ced6, crate: 0x4a7fb5, pillar: 0xbfbcb5, charger: 0x2b2e33, box: 0xa47b4f };

  // ------------------------------------------------------------------
  // Bausteine
  // ------------------------------------------------------------------
  let nextObj = 1;
  function box(x, y, w, d, z0, z1, o) {
    return Object.assign({ x, y, w, d, z0, z1, rot: 0, color: COL.wall, kind: 'wall' }, o || {});
  }
  function wallRect(x0, y0, x1, y1, h) {
    const t = 0.1;
    return [
      box((x0 + x1) / 2, y0 - t / 2, x1 - x0 + 2 * t, t, 0, h, { kind: 'wall' }),
      box((x0 + x1) / 2, y1 + t / 2, x1 - x0 + 2 * t, t, 0, h, { kind: 'wall' }),
      box(x0 - t / 2, (y0 + y1) / 2, t, y1 - y0, 0, h, { kind: 'wall' }),
      box(x1 + t / 2, (y0 + y1) / 2, t, y1 - y0, 0, h, { kind: 'wall' }),
    ];
  }
  /** Tisch: Platte + 4 Beine; der Lidar sieht nur die Beine */
  function table(name, x, y, w, d, rot, h) {
    h = h || 0.75;
    const out = [box(x, y, w, d, h - 0.03, h, { rot, kind: 'tabletop', color: COL.tableTop, label: name, group: name })];
    const c = Math.cos(rot),
      s = Math.sin(rot);
    for (const [lx, ly] of [
      [w / 2 - 0.05, d / 2 - 0.05],
      [-w / 2 + 0.05, d / 2 - 0.05],
      [w / 2 - 0.05, -d / 2 + 0.05],
      [-w / 2 + 0.05, -d / 2 + 0.05],
    ])
      out.push(box(x + c * lx - s * ly, y + s * lx + c * ly, 0.05, 0.05, 0, h - 0.03, { rot, kind: 'leg', color: COL.leg, group: name }));
    W.surfaces.push({ name, x, y, w, d, rot, z: h });
    return out;
  }
  /** Regal mit Böden (Sockel und Seitenwände sind für den Lidar sichtbar) */
  function shelf(name, x, y, w, d, rot, levels) {
    const out = [box(x, y, w, d, 0, 0.12, { rot, kind: 'shelf', color: COL.shelf, label: name, group: name })];
    const c = Math.cos(rot),
      s = Math.sin(rot);
    for (const sx of [-1, 1]) out.push(box(x + c * sx * (w / 2 - 0.02), y + s * sx * (w / 2 - 0.02), 0.04, d, 0, 1.9, { rot, kind: 'shelf', color: COL.shelf, group: name }));
    out.push(box(x - s * (d / 2 - 0.01), y + c * (d / 2 - 0.01), w, 0.02, 0.12, 1.9, { rot, kind: 'shelfback', color: COL.board, group: name }));
    for (const z of levels) {
      out.push(box(x, y, w - 0.08, d, z - 0.02, z, { rot, kind: 'board', color: COL.board, group: name }));
      W.surfaces.push({ name: name + ' ' + z.toFixed(2) + ' m', x, y, w: w - 0.08, d, rot, z });
    }
    return out;
  }
  // Abmessungen (m) und Masse (kg, Annahme) je Objektart; Kiste: Transportbehälter 400 x 300 x 220 mm mit Griffen an den Stirnseiten
  const OBJ = {
    cube: { size: [0.05, 0.05, 0.05], mass: 0.1 },
    cyl: { size: [0.07, 0.07, 0.11], mass: 0.2 },
    bottle: { size: [0.06, 0.06, 0.18], mass: 0.5 },
    tray: { size: [0.46, 0.3, 0.05], mass: 1.5 },
    box: { size: [0.4, 0.3, 0.22], mass: 4.0 },
  };
  function obj(kind, name, x, y, z, color, o) {
    const { size, mass } = OBJ[kind];
    const T = FD.M4.mul(FD.M4.trans(x, y, z + size[2] / 2), FD.M4.rotZ((o && o.yaw) || 0));
    return Object.assign({ id: nextObj++, kind, name, size: size.slice(), mass, color, T, held: null, home: new Float64Array(T) }, o || {});
  }
  /** Zielpose vor einer Fläche: Roboter blickt auf die Fläche, Abstand der TMR-Mitte zur Kante */
  function placeBefore(surfName, side, gap) {
    const sf = W.surfaces.find((s) => s.name === surfName);
    const c = Math.cos(sf.rot),
      s = Math.sin(sf.rot);
    // side: Normale der Kante im lokalen KS der Fläche
    const n = { '+x': [1, 0], '-x': [-1, 0], '+y': [0, 1], '-y': [0, -1] }[side];
    const half = n[0] ? sf.w / 2 : sf.d / 2;
    const dist = half + C.tmr.L / 2 + (gap == null ? 0.04 : gap);
    const nx = c * n[0] - s * n[1],
      ny = s * n[0] + c * n[1];
    return { x: sf.x + nx * dist, y: sf.y + ny * dist, th: Math.atan2(-ny, -nx), surf: surfName };
  }

  // ------------------------------------------------------------------
  // Szenarien
  // ------------------------------------------------------------------
  W.SCENARIOS = {
    labor: {
      name: 'Labor (Mobile Manipulation)',
      bounds: [-5.5, -4, 5.5, 4],
      build() {
        const o = [];
        o.push(...wallRect(-5.5, -4, 5.5, 4, 1.2));
        o.push(...table('Tisch A', 3.2, 2.6, 1.6, 0.8, 0, 0.75));
        o.push(...table('Tisch B', 3.6, -2.4, 1.2, 0.8, Math.PI / 2, 0.75));
        o.push(...table('Werkbank', -1.2, 3.3, 2.0, 0.7, 0, 0.9));
        o.push(...shelf('Regal', -4.6, 1.2, 1.2, 0.45, Math.PI / 2, [0.45, 0.9, 1.35]));
        o.push(box(-1.0, -2.4, 0.4, 0.4, 0, 2.5, { kind: 'pillar', color: COL.pillar, label: 'Säule' }));
        o.push(box(-2.2, -3.55, 1.6, 0.7, 0, 0.9, { kind: 'cabinet', color: COL.board, label: 'Schrank' }));
        W.surfaces.push({ name: 'Schrank', x: -2.2, y: -3.55, w: 1.6, d: 0.7, rot: 0, z: 0.9 }); // Ablage für die Kiste
        o.push(box(1.4, 3.4, 0.6, 0.4, 0, 0.6, { kind: 'crate', color: COL.crate, label: 'Kiste' }));
        // Ladestation (420 x 390 x 1000 mm) an der Wand, Ladepad (SEPA) davor auf dem Boden
        o.push(box(-5.29, -2.4, 0.39, 0.42, 0, 1.0, { kind: 'charger', color: COL.charger, label: 'Ladestation' }));
        W.charger = { x: -5.095, y: -2.4, dock: { x: -5.095 + C.tmr.L / 2 + 0.03, y: -2.4, th: 0 } };
        W.objects.push(obj('cube', 'Würfel rot', 3.0, 2.5, 0.75, 0xe03131), obj('cube', 'Würfel grün', 3.25, 2.42, 0.75, 0x2f9e44), obj('cube', 'Würfel blau', 3.5, 2.55, 0.75, 0x1971c2));
        W.objects.push(obj('cyl', 'Becher', 2.75, 2.45, 0.75, 0xf08c00));
        W.objects.push(obj('bottle', 'Flasche', -4.5, 1.0, 0.45, 0x0c8599));
        W.objects.push(obj('tray', 'Tablett', 3.55, -2.4, 0.75, 0x495057, { yaw: Math.PI / 2 }));
        W.objects.push(obj('box', 'Transportkiste', -0.6, 3.17, 0.9, 0x1864ab));
        W.places = {
          Start: { x: 0, y: 0, th: 0 },
          'Tisch A': placeBefore('Tisch A', '-y'),
          'Tisch B': placeBefore('Tisch B', '+y'),
          Werkbank: placeBefore('Werkbank', '-y'),
          Regal: placeBefore('Regal 0.90 m', '-y', 0.06),
          Schrank: placeBefore('Schrank', '+y', 0.1),
          'Vor Ladestation': { x: -3.4, y: -2.4, th: Math.PI },
        };
        return o;
      },
      person: [
        [-2.0, -1.5],
        [2.2, -1.5],
        [2.2, 1.2],
        [-2.0, 1.2],
      ],
    },
    lager: {
      name: 'Lager (Regalgassen)',
      bounds: [-8, -5, 8, 5],
      build() {
        const o = [];
        o.push(...wallRect(-8, -5, 8, 5, 1.2));
        for (let i = 0; i < 4; i++) {
          const x = -4.5 + i * 2.6;
          o.push(...shelf('Regal ' + (i + 1) + 'a', x, 1.6, 2.4, 0.5, -Math.PI / 2, [0.5, 1.0, 1.5]));
          o.push(...shelf('Regal ' + (i + 1) + 'b', x + 0.55, 1.6, 2.4, 0.5, Math.PI / 2, [0.5, 1.0, 1.5]));
        }
        o.push(...table('Kommissionierplatz', -6.4, -3.6, 1.6, 0.8, 0, 0.8));
        o.push(...table('Packtisch', 5.8, -3.6, 1.6, 0.8, 0, 0.8));
        o.push(box(0, -2.2, 0.4, 0.4, 0, 3, { kind: 'pillar', color: COL.pillar, label: 'Säule' }));
        o.push(box(7.79, 3.0, 0.39, 0.42, 0, 1.0, { kind: 'charger', color: COL.charger, label: 'Ladestation' }));
        W.charger = { x: 7.595, y: 3.0, dock: { x: 7.595 - C.tmr.L / 2 - 0.03, y: 3.0, th: Math.PI } };
        W.objects.push(obj('cube', 'Paket klein', -6.6, -3.55, 0.8, 0xc08a4a), obj('cyl', 'Dose', -6.2, -3.5, 0.8, 0xe03131));
        W.objects.push(obj('bottle', 'Flasche', -4.5, 1.5, 1.0, 0x0c8599));
        W.objects.push(obj('tray', 'Tablett', 5.8, -3.6, 0.8, 0x495057));
        W.objects.push(obj('box', 'Transportkiste', -5.85, -3.42, 0.8, 0x1864ab));
        W.places = {
          Start: { x: 0, y: -3.4, th: 0 },
          Kommissionierplatz: placeBefore('Kommissionierplatz', '+y'),
          Packtisch: placeBefore('Packtisch', '+y'),
          'Gasse 1': { x: -2.9, y: 0.0, th: Math.PI / 2 },
          'Gasse 3': { x: 2.27, y: 0.0, th: Math.PI / 2 },
          'Regal 1a': placeBefore('Regal 1a 1.00 m', '-y', 0.25),
          'Vor Ladestation': { x: 6.0, y: 3.0, th: 0 },
        };
        return o;
      },
      person: [
        [-6.5, -1.8],
        [6.5, -1.8],
      ],
    },
    parcours: {
      name: 'Parcours (Navigation)',
      bounds: [-6, -4, 6, 4],
      build() {
        const o = [];
        o.push(...wallRect(-6, -4, 6, 4, 1.0));
        // Trennwand mit Tür (0,9 m)
        o.push(box(-1.5, -1.95, 0.12, 4.1, 0, 1.0), box(-1.5, 2.95, 0.12, 2.1, 0, 1.0));
        // Engstelle
        o.push(box(2.0, 2.2, 0.12, 3.6, 0, 1.0), box(2.0, -2.2, 0.12, 3.6, 0, 1.0));
        const rnd = [
          [-4.2, 2.3, 0.6, 0.6],
          [-3.6, -2.4, 0.9, 0.5],
          [-4.6, -0.4, 0.4, 0.4],
          [0.2, 2.6, 0.7, 0.7],
          [0.4, -1.2, 0.5, 1.2],
          [3.6, 1.2, 0.8, 0.8],
          [4.6, -2.2, 0.6, 1.0],
          [3.4, -0.9, 0.3, 0.3],
        ];
        for (const [x, y, w, d] of rnd) o.push(box(x, y, w, d, 0, 0.8, { kind: 'crate', color: COL.crate }));
        o.push(box(-0.6, 0.6, 0.35, 0.35, 0, 2.5, { kind: 'pillar', color: COL.pillar }));
        W.charger = null;
        W.places = { Start: { x: -4.6, y: 1.0, th: 0 }, Ziel: { x: 4.8, y: 0.4, th: 0 }, Mitte: { x: 0.6, y: 0.4, th: Math.PI / 2 } };
        return o;
      },
      person: [
        [-0.5, -3.2],
        [-0.5, 3.2],
      ],
    },
    teleop: {
      // Arbeitsplatz für die Teleoperation mit dem GELLO Duo: Tisch direkt vor dem Roboter (Startpose),
      // Würfel für beide Arme, leere Kiste zum Einsortieren bzw. zweiarmigen Anheben an den Griffen.
      // Lage nach Erreichbarkeit mit senkrecht nach unten zeigendem Greifer (Spine 0,6 m): beide Arme
      // erreichen x = 0,65 … 1,05 m vor der Basismitte, |y| ≤ 0,3 m; links bis y = +0,5 m, rechts bis −0,5 m.
      name: 'Teleoperation (Tisch mit Würfeln)',
      bounds: [-3, -2.5, 3, 2.5],
      build() {
        const o = [];
        o.push(...wallRect(-3, -2.5, 3, 2.5, 1.0));
        o.push(...table('Arbeitstisch', 0.85, 0, 0.7, 1.2, 0, 0.75));
        W.charger = null;
        const cubes = [
          ['Würfel rot', 0.97, 0.1, 0xe03131],
          ['Würfel grün', 1.0, 0.25, 0x2f9e44],
          ['Würfel blau', 0.72, 0.33, 0x1971c2],
          ['Würfel gelb', 0.97, -0.1, 0xf2c200],
          ['Würfel orange', 1.0, -0.25, 0xf76707],
          ['Würfel violett', 0.72, -0.33, 0x7048e8],
        ];
        for (const [n, x, y, c] of cubes) W.objects.push(obj('cube', n, x, y, 0.75, c));
        // leere Kiste (400 x 300 x 220 mm, Annahme 1,3 kg) vorn auf dem Tisch, Griffe links/rechts → mit beiden
        // Greifern anheben; die Würfel liegen dahinter (unter den Greifern in der Grundstellung) und daneben
        W.objects.push(obj('box', 'Kiste', 0.75, 0, 0.75, 0x1864ab, { yaw: Math.PI / 2, empty: true, mass: 1.3 }));
        W.places = { Start: { x: 0, y: 0, th: 0 }, 'Abstand 1 m': { x: -1.0, y: 0, th: 0 } };
        return o;
      },
      person: [
        [-2.2, -1.8],
        [-2.2, 1.8],
      ],
    },
    sortieren: {
      // Use Case „Würfel sortieren und einlagern“: farbige Würfel vom Sortiertisch in zwei Kisten mit Farbkennung am Rand
      // sortieren, danach die Kisten zweiarmig an den Griffen in eines von zwei Regalen (ca. 4 bzw. 6 m entfernt) auf den
      // markierten Platz stellen. Zuordnung Farbe → Kiste und Kiste → Regalplatz: W.sort (Reiter Mobile Manipulation).
      name: 'Sortieren & Einlagern (Regale)',
      bounds: [-9, -5, 2.5, 4.5],
      armPose: 'carry', // Arme starten über den Kisten (Grundstellung läge mit den Fingern an Kiste A)
      build() {
        const o = [];
        o.push(...wallRect(-9, -5, 2.5, 4.5, 1.2));
        // Sortiertisch (0,8 x 2,6 m); der Roboter arbeitet von der +x-Kante aus (Blick zur Wand)
        const TX = -6.5;
        o.push(...table('Sortiertisch', TX, 0, 0.8, 2.6, 0, 0.75));
        // zwei Regale (Front jeweils zum Sortierplatz): Regal 1 links vom Roboter an der Seitenwand (ca. 4 m),
        // Regal 2 hinter dem Roboter (ca. 6 m); auf beiden Wegen liegt ein Hindernis auf der direkten Linie
        const RD = 0.45,
          RW = 2.0;
        W.slots = [];
        for (const [name, x, y, rot] of [
          ['Regal 1', -4.7, -4.55, Math.PI], // Front nach +y
          ['Regal 2', 0.45, 0.0, -Math.PI / 2], // Front nach −x
        ]) {
          o.push(...shelf(name, x, y, RW, RD, rot, [0.3, 0.75, 1.85])); // oberer Boden hoch: Ellbogen beim Einstellen bis ca. 1,6 m
          // zwei markierte Stellplätze auf dem mittleren Boden (0,75 m) – Kistenmitte 0,2 m hinter der Vorderkante
          const c = Math.cos(rot),
            s = Math.sin(rot);
          [0.3, -0.3].forEach((lat, k) => { // Abstand zur Seitenwand: Ellbogen ragt beim Abstellen seitlich aus
            const ly = -RD / 2 + 0.2;
            W.slots.push({
              name: name + ' · Platz ' + (k + 1),
              short: name.replace('Regal ', 'R') + '-P' + (k + 1),
              shelf: name,
              p: [x + c * lat - s * ly, y + s * lat + c * ly, 0.75],
              yaw: rot, // Kiste: Griffachse entlang der Regalbreite
              th: Math.atan2(c, -s), // Roboter blickt ins Regal
              size: [0.44, 0.34],
            });
          });
        }
        // Hindernisse auf den direkten Wegen: Palettenreihe vor Regal 2, Gitterwagen vor Regal 1, dazu eine Säule
        o.push(box(-2.4, 0.0, 0.8, 2.4, 0, 1.0, { kind: 'crate', color: COL.crate, label: 'Paletten' }));
        o.push(box(-5.1, -2.05, 1.4, 0.6, 0, 1.1, { kind: 'crate', color: COL.crate, label: 'Gitterwagen' }));
        o.push(box(-1.0, 3.0, 0.4, 0.4, 0, 3, { kind: 'pillar', color: COL.pillar, label: 'Säule' }));
        o.push(box(-8.79, -3.4, 0.39, 0.42, 0, 1.0, { kind: 'charger', color: COL.charger, label: 'Ladestation' }));
        W.charger = { x: -8.595, y: -3.4, dock: { x: -8.595 + C.tmr.L / 2 + 0.03, y: -3.4, th: 0 } };
        // Sortierplatz: der Roboter steht während des Sortierens fest vor der Tischkante (Blick −x, links = Welt −y).
        // Alles liegt in Reichweite beider Arme mit senkrechtem Greifer bei Spine 0,6 m (x 0,65 … 1,05 m vor der
        // Basismitte; linker Arm bis y = +0,5 m, rechter bis −0,5 m im TMR-KS): Kiste A links (linker Arm), Kiste B
        // rechts (rechter Arm), Würfel in zwei Reihen dazwischen. Gefahren wird erst zum Aufnehmen der Kisten.
        const edge = TX + 0.4;
        const SP = { x: edge + 0.42, y: 0, th: Math.PI };
        W.sortPose = SP;
        const at = (xr, yr) => [SP.x - xr, SP.y - yr]; // TMR-KS am Sortierplatz → Welt
        W.objects.push(obj('box', 'Kiste A', ...at(0.79, 0.42), 0.75, 0x495057, { yaw: Math.PI / 2, empty: true, mass: 1.3, sortKey: 'A' }));
        W.objects.push(obj('box', 'Kiste B', ...at(0.79, -0.42), 0.75, 0x495057, { yaw: Math.PI / 2, empty: true, mass: 1.3, sortKey: 'B' }));
        const n = (W.sort && W.sort.perColor) || 2;
        const tags = [];
        for (let k = 0; k < n; k++) tags.push(...W.SORT_COLORS.map((c) => c[0]));
        const perm = W.sortPerm(tags.length);
        const spots = [];
        for (const xr of [0.8, 0.95]) for (const yr of [0.12, 0.04, -0.04, -0.12]) spots.push(at(xr, yr)); // Finger (geöffnet ±79 mm) passen zwischen Würfel und Kistenwand
        tags.forEach((tag, i) => {
          const [x, y] = spots[perm[i]];
          const cnt = tags.slice(0, i + 1).filter((t) => t === tag).length;
          W.objects.push(obj('cube', 'Würfel ' + tag + (n > 1 ? ' ' + cnt : ''), x, y, 0.75, W.SORT_COLORS.find((c) => c[0] === tag)[1], { tag }));
        });
        W.places = {
          Start: Object.assign({}, SP),
          Sortierplatz: Object.assign({}, SP),
          'Regal 1': { x: -4.7, y: -3.0, th: -Math.PI / 2 },
          'Regal 2': { x: -1.1, y: 0, th: 0 },
          'Vor Ladestation': { x: -7.0, y: -3.4, th: Math.PI },
        };
        return o;
      },
      person: [
        [-3.6, -4.2],
        [-3.6, 3.9],
      ],
    },
    leer: {
      name: 'Leere Halle',
      bounds: [-6, -6, 6, 6],
      build() {
        W.charger = null;
        W.places = { Start: { x: 0, y: 0, th: 0 }, 'Punkt A': { x: 3, y: 2, th: Math.PI / 2 }, 'Punkt B': { x: -3, y: -2, th: Math.PI } };
        const o = wallRect(-6, -6, 6, 6, 0.8);
        o.push(...table('Tisch', 2.5, -2.5, 1.2, 0.8, 0, 0.75));
        W.objects.push(obj('cube', 'Würfel', 2.4, -2.5, 0.75, 0xe03131));
        return o;
      },
      person: [
        [-3, 3],
        [3, 3],
      ],
    },
  };

  // ------------------------------------------------------------------
  // Sortieraufgabe: Würfelfarben, Zuordnung Farbe → Kiste (Farbkennung am Kistenrand), Kiste → Regalplatz
  // ------------------------------------------------------------------
  W.SORT_COLORS = [
    ['rot', 0xe03131],
    ['grün', 0x2f9e44],
    ['blau', 0x1971c2],
    ['gelb', 0xf2c200],
  ];
  W.sort = Object.assign(
    { assign: { rot: 'A', gelb: 'A', grün: 'B', blau: 'B' }, slot: { A: 'Regal 1 · Platz 1', B: 'Regal 2 · Platz 2' }, perColor: 2, seed: 0 },
    FD.store.get('sort', {})
  );
  W.saveSort = () => FD.store.set('sort', W.sort);
  /** Farbkennung einer Kiste: Liste der zugeordneten Würfelfarben [[name, hex], …] */
  W.sortCode = (key) => W.SORT_COLORS.filter((c) => W.sort.assign[c[0]] === key);
  /** Kiste, in die ein Würfel gehört */
  W.sortBoxFor = (cube) => W.objects.find((o) => o.sortKey && o.sortKey === W.sort.assign[cube.tag]);
  /** Regalplatz, der einer Kiste zugeordnet ist (Markierung in den Farben der Kistenkennung) */
  W.slotFor = (key) => (W.slots || []).find((s) => s.name === W.sort.slot[key]);
  /** Anordnung der Würfel auf dem Tisch: seed 0 = feste Mischung, sonst pseudozufällig */
  W.sortPerm = function (n) {
    const idx = [...Array(n).keys()];
    let s = W.sort.seed || 0;
    if (!s) return n === 8 ? [0, 5, 2, 7, 4, 1, 6, 3] : n === 4 ? [1, 3, 0, 2] : idx;
    for (let i = n - 1; i > 0; i--) {
      s = (s * 1103515245 + 12345) % 2147483648;
      const j = s % (i + 1);
      [idx[i], idx[j]] = [idx[j], idx[i]];
    }
    return idx;
  };

  // ------------------------------------------------------------------
  // Aufbau, Belegungskarten, Abstandsfeld
  // ------------------------------------------------------------------
  W.load = function (key) {
    const sc = W.SCENARIOS[key] || W.SCENARIOS.labor;
    W.scenario = W.SCENARIOS[key] ? key : 'labor';
    W.surfaces = [];
    W.objects = [];
    W.slots = [];
    nextObj = 1;
    W.obstacles = sc.build();
    W.bounds = sc.bounds;
    W.personPath = sc.person || null;
    W.armPose = sc.armPose || 'home';
    W.buildGrids();
    FD.emit('world');
  };

  /** Ecken eines (gedrehten) Quaders in der Ebene */
  W.corners = function (b) {
    const c = Math.cos(b.rot),
      s = Math.sin(b.rot),
      hw = b.w / 2,
      hd = b.d / 2;
    return [
      [-hw, -hd],
      [hw, -hd],
      [hw, hd],
      [-hw, hd],
    ].map(([u, v]) => [b.x + c * u - s * v, b.y + s * u + c * v]);
  };
  const inRot = (b, x, y, m) => {
    const c = Math.cos(b.rot),
      s = Math.sin(b.rot);
    const dx = x - b.x,
      dy = y - b.y;
    const u = c * dx + s * dy,
      v = -s * dx + c * dy;
    return Math.abs(u) <= b.w / 2 + (m || 0) && Math.abs(v) <= b.d / 2 + (m || 0);
  };
  W.inBox = inRot;
  /** Lidar-relevant: schneidet die Scan-Ebene */
  W.inScan = (b) => b.z0 <= LIDAR_Z && b.z1 >= LIDAR_Z;

  /** Rasterkarte: nav = alles, was im Weg steht (inkl. Tischflächen); scan = was der Lidar sieht */
  W.buildGrids = function () {
    const [x0, y0, x1, y1] = W.bounds;
    const nx = Math.ceil((x1 - x0) / RES) + 4,
      ny = Math.ceil((y1 - y0) / RES) + 4;
    const ox = x0 - 2 * RES,
      oy = y0 - 2 * RES;
    const nav = new Uint8Array(nx * ny),
      scan = new Uint8Array(nx * ny);
    for (const b of W.obstacles) {
      const cs = W.corners(b);
      const bx0 = Math.min(...cs.map((c) => c[0])),
        bx1 = Math.max(...cs.map((c) => c[0]));
      const by0 = Math.min(...cs.map((c) => c[1])),
        by1 = Math.max(...cs.map((c) => c[1]));
      const i0 = Math.max(0, Math.floor((bx0 - ox) / RES)),
        i1 = Math.min(nx - 1, Math.ceil((bx1 - ox) / RES));
      const j0 = Math.max(0, Math.floor((by0 - oy) / RES)),
        j1 = Math.min(ny - 1, Math.ceil((by1 - oy) / RES));
      const sc = W.inScan(b),
        nv = b.z0 < C.spine.col.top;
      for (let j = j0; j <= j1; j++)
        for (let i = i0; i <= i1; i++) {
          const x = ox + (i + 0.5) * RES,
            y = oy + (j + 0.5) * RES;
          if (inRot(b, x, y, RES * 0.35)) {
            if (nv) nav[j * nx + i] = 1;
            if (sc) scan[j * nx + i] = 1;
          }
        }
    }
    W.grid = { nx, ny, ox, oy, res: RES, nav, scan };
    W.grid.dScan = distanceField(scan, nx, ny);
    W.grid.dNav = distanceField(nav, nx, ny);
    // Strecken für die Strahlverfolgung (nur Scan-Ebene)
    W.segs = [];
    for (const b of W.obstacles) {
      if (!W.inScan(b)) continue;
      const cs = W.corners(b);
      for (let k = 0; k < 4; k++) W.segs.push([cs[k][0], cs[k][1], cs[(k + 1) % 4][0], cs[(k + 1) % 4][1]]);
    }
  };
  W.cell = (x, y) => [Math.floor((x - W.grid.ox) / RES), Math.floor((y - W.grid.oy) / RES)];
  W.cellCenter = (i, j) => [W.grid.ox + (i + 0.5) * RES, W.grid.oy + (j + 0.5) * RES];
  /** Abstand zum nächsten belegten Feld [m] (Feld: 'dScan' oder 'dNav') */
  W.dist = function (x, y, field) {
    const g = W.grid;
    const i = Math.floor((x - g.ox) / RES),
      j = Math.floor((y - g.oy) / RES);
    if (i < 0 || j < 0 || i >= g.nx || j >= g.ny) return 0;
    return g[field || 'dScan'][j * g.nx + i];
  };

  /** Euklidisches Abstandsfeld (Felzenszwalb, exakt) in m */
  W.distanceField = (occ, nx, ny) => distanceField(occ, nx, ny);
  function distanceField(occ, nx, ny) {
    const INF = 1e12;
    const f = new Float64Array(Math.max(nx, ny));
    const d = new Float64Array(Math.max(nx, ny));
    const v = new Int32Array(Math.max(nx, ny));
    const z = new Float64Array(Math.max(nx, ny) + 1);
    const g = new Float64Array(nx * ny);
    for (let k = 0; k < nx * ny; k++) g[k] = occ[k] ? 0 : INF;
    function dt1(n) {
      let k = 0;
      v[0] = 0;
      z[0] = -INF;
      z[1] = INF;
      for (let q = 1; q < n; q++) {
        let s = (f[q] + q * q - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
        while (s <= z[k]) {
          k--;
          s = (f[q] + q * q - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
        }
        k++;
        v[k] = q;
        z[k] = s;
        z[k + 1] = INF;
      }
      k = 0;
      for (let q = 0; q < n; q++) {
        while (z[k + 1] < q) k++;
        d[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
      }
    }
    for (let i = 0; i < nx; i++) {
      for (let j = 0; j < ny; j++) f[j] = g[j * nx + i];
      dt1(ny);
      for (let j = 0; j < ny; j++) g[j * nx + i] = d[j];
    }
    for (let j = 0; j < ny; j++) {
      for (let i = 0; i < nx; i++) f[i] = g[j * nx + i];
      dt1(nx);
      for (let i = 0; i < nx; i++) g[j * nx + i] = Math.sqrt(d[i]) * RES;
    }
    return g;
  }

  // ------------------------------------------------------------------
  // Strahlverfolgung (Lidar) gegen Hindernis-Strecken und dynamische Kreise (Person)
  // ------------------------------------------------------------------
  W.raycast = function (x, y, dx, dy, maxR, circles) {
    let best = maxR;
    const segs = W.segs;
    for (let k = 0; k < segs.length; k++) {
      const s = segs[k];
      const ex = s[2] - s[0],
        ey = s[3] - s[1];
      const den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const wx = s[0] - x,
        wy = s[1] - y;
      const t = (wx * ey - wy * ex) / den;
      if (t <= 0 || t >= best) continue;
      const u = (wx * dy - wy * dx) / den;
      if (u >= 0 && u <= 1) best = t;
    }
    if (circles)
      for (const c of circles) {
        const fx = x - c.x,
          fy = y - c.y;
        const b = fx * dx + fy * dy,
          cc = fx * fx + fy * fy - c.r * c.r;
        const disc = b * b - cc;
        if (disc < 0) continue;
        const t = -b - Math.sqrt(disc);
        if (t > 0 && t < best) best = t;
      }
    return best;
  };

  /** Höchste Ablagefläche unter einem Punkt (für fallengelassene Objekte) */
  W.supportZ = function (x, y, zMax) {
    let z = 0;
    for (const s of W.surfaces) if (s.z <= zMax + 1e-3 && s.z > z && inRot(s, x, y, 0)) z = s.z;
    return z;
  };
  W.surfaceAt = function (x, y, zMax) {
    let best = null;
    for (const s of W.surfaces) if (s.z <= zMax + 1e-3 && (!best || s.z > best.z) && inRot(s, x, y, 0)) best = s;
    return best;
  };
})();

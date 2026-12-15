/* MobileFR3DuoSim – 3D-Darstellung (Three.js, z nach oben): Umgebung, Roboter, Sensoren, Overlays, Ansichten, Kameras */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const M4 = FD.M4,
    K = FD.kin,
    W = FD.world;

  const VW = (FD.view = {
    show: Object.assign({ tcp: true, labels: true, frames: false, trace: true, path: true, lidar: true, rays: false, particles: true, ghosts: true, workspace: false, fields: true, search: false, cad: true }, FD.store.get('show', {})),
    viewName: 'iso',
    pip: FD.store.get('pip', null),
    mapMode: 'off',
    VIEWS: [
      ['iso', 'Isometrisch', '1'],
      ['vorne', 'Vorne', '2'],
      ['seite', 'Seite', '3'],
      ['oben', 'Draufsicht', '4'],
      ['folgen', 'Folgen', '5'],
      ['kopf', 'Kopfkamera (ZED Mini)', '6'],
      ['handL', 'Handkamera links (D405)', '7'],
      ['handR', 'Handkamera rechts (D405)', '8'],
      ['front', 'Frontkamera (D455)', '9'],
      ['heck', 'Heckkamera (D455)', '0'],
      ['links', 'Seitenkamera links (D455)', ''],
      ['rechts', 'Seitenkamera rechts (D455)', ''],
      ['gello', 'GELLO + FR3 Duo', ''],
    ],
    /** Kameras auf dem Roboter (Ansicht folgt dem Roboter, keine Maussteuerung) */
    ROBOT_CAMS: ['kopf', 'handL', 'handR', 'front', 'heck', 'links', 'rechts'],
  });
  let renderer, scene, camera, controls, el, pipCam, raycaster;
  const groups = {};
  const robot = { arms: {} };
  let followOffset = null,
    followTarget = null,
    followDrag = false;

  const mat = (color, o) => new THREE.MeshStandardMaterial(Object.assign({ color, roughness: 0.55, metalness: 0.05 }, o || {}));
  const setM = (obj, T) => {
    obj.matrix.set(T[0], T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8], T[9], T[10], T[11], 0, 0, 0, 1);
    obj.matrixWorldNeedsUpdate = true;
  };
  const fixed = (o) => {
    o.matrixAutoUpdate = false;
    return o;
  };
  /** Zylinder entlang der lokalen z-Achse von z0 bis z1 */
  function cylZ(r, z0, z1, m, seg) {
    const g = new THREE.CylinderGeometry(r, r, z1 - z0, seg || 28);
    g.rotateX(Math.PI / 2);
    g.translate(0, 0, (z0 + z1) / 2);
    const me = new THREE.Mesh(g, m);
    me.castShadow = true;
    me.receiveShadow = true;
    return me;
  }
  /** Zylinder zwischen zwei Punkten (lokal) */
  function cylAB(r, a, b, m) {
    const va = new THREE.Vector3(...a),
      vb = new THREE.Vector3(...b);
    const len = va.distanceTo(vb);
    const g = new THREE.CylinderGeometry(r, r, len, 24);
    const me = new THREE.Mesh(g, m);
    me.position.copy(va).add(vb).multiplyScalar(0.5);
    me.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), vb.clone().sub(va).normalize());
    me.castShadow = true;
    return me;
  }
  function boxM(w, d, h, m, x, y, z) {
    const me = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m);
    me.position.set(x || 0, y || 0, z || 0);
    me.castShadow = true;
    me.receiveShadow = true;
    return me;
  }
  /** abgerundeter Quader (Grundriss mit Radius r) */
  function roundBox(w, d, h, r, m, z) {
    const s = new THREE.Shape();
    const x = -w / 2,
      y = -d / 2;
    s.moveTo(x + r, y);
    s.lineTo(x + w - r, y);
    s.quadraticCurveTo(x + w, y, x + w, y + r);
    s.lineTo(x + w, y + d - r);
    s.quadraticCurveTo(x + w, y + d, x + w - r, y + d);
    s.lineTo(x + r, y + d);
    s.quadraticCurveTo(x, y + d, x, y + d - r);
    s.lineTo(x, y + r);
    s.quadraticCurveTo(x, y, x + r, y);
    const g = new THREE.ExtrudeGeometry(s, { depth: h, bevelEnabled: true, bevelThickness: 0.006, bevelSize: 0.006, bevelSegments: 2 });
    const me = new THREE.Mesh(g, m);
    me.position.z = z || 0;
    me.castShadow = true;
    me.receiveShadow = true;
    return me;
  }
  /** Textschild (Sprite) */
  function label(text, color) {
    const cv = document.createElement('canvas');
    const ctx = cv.getContext('2d');
    const fs = 44;
    ctx.font = `600 ${fs}px system-ui, sans-serif`;
    const w = Math.ceil(ctx.measureText(text).width) + 28;
    cv.width = w;
    cv.height = fs + 22;
    ctx.font = `600 ${fs}px system-ui, sans-serif`;
    ctx.fillStyle = 'rgba(20,24,30,0.78)';
    const r = 14;
    ctx.beginPath();
    ctx.moveTo(r, 0);
    ctx.arcTo(w, 0, w, cv.height, r);
    ctx.arcTo(w, cv.height, 0, cv.height, r);
    ctx.arcTo(0, cv.height, 0, 0, r);
    ctx.arcTo(0, 0, w, 0, r);
    ctx.fill();
    ctx.fillStyle = color || '#ffffff';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 14, cv.height / 2 + 2);
    const tex = new THREE.CanvasTexture(cv);
    tex.anisotropy = 4;
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
    const hgt = 0.12;
    sp.scale.set((hgt * cv.width) / cv.height, hgt, 1);
    sp.renderOrder = 10;
    return sp;
  }

  /** Zylinder mit Halbkugel-Enden entlang der lokalen z-Achse (Gelenkgehäuse des FR3), Gesamtlänge z0 … z1 */
  function capZ(r, z0, z1, m) {
    const len = Math.max(0.001, z1 - z0 - 2 * r);
    const g = THREE.CapsuleGeometry ? new THREE.CapsuleGeometry(r, len, 8, 28) : new THREE.CylinderGeometry(r, r, z1 - z0, 28);
    g.rotateX(Math.PI / 2);
    g.translate(0, 0, (z0 + z1) / 2);
    const me = new THREE.Mesh(g, m);
    me.castShadow = true;
    me.receiveShadow = true;
    return me;
  }
  /** Canvas-Textur (Schriftzug, Lochmuster); draw(ctx, w, h) */
  function canvasTex(w, h, draw) {
    const cv = document.createElement('canvas');
    cv.width = w;
    cv.height = h;
    draw(cv.getContext('2d'), w, h);
    const tex = new THREE.CanvasTexture(cv);
    tex.encoding = THREE.sRGBEncoding;
    tex.anisotropy = 4;
    return tex;
  }
  /** Fläche mit Textur, Normale −y (von rechts lesbar) */
  function sidePlane(w, h, tex, x, y, z) {
    const me = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshStandardMaterial({ map: tex, transparent: true, roughness: 0.5 }));
    me.rotation.x = Math.PI / 2;
    me.position.set(x, y, z);
    return me;
  }
  /** dieselbe Fläche gespiegelt auf der linken Seite (+y), ebenfalls von außen lesbar */
  function sidePlaneL(w, h, tex, x, y, z) {
    const g = new THREE.Group();
    g.rotation.z = Math.PI;
    g.add(sidePlane(w, h, tex, -x, y, z));
    return g;
  }

  // ------------------------------------------------------------------
  // Roboter-Modell (prozedural; Maße nach Datenblatt und Handbuch, Gestalt und Farben nach Herstellerbildern:
  // TMR-Unterbau anthrazit, Oberteil weiß mit Lochblech-Deck; Spine weiß mit schwarzer Führung; FR3 weiß; Greifer schwarz)
  // ------------------------------------------------------------------
  function buildRobot() {
    const col = C.colors;
    // Robotermaterialien mit sRGB-Farbwerten (wie in den Herstellerbildern) – ohne Umrechnung wirken dunkle Töne zu hell
    const mat = (hex, o) => new THREE.MeshStandardMaterial(Object.assign({ color: new THREE.Color(hex).convertSRGBToLinear(), roughness: 0.55, metalness: 0.05 }, o || {}));
    const mShell = mat(col.shell, { roughness: 0.32, metalness: 0 }),
      mBase = mat(col.base, { roughness: 0.55, metalness: 0.15 }),
      mBlack = mat(col.black, { roughness: 0.6 }),
      mArm = mat(col.arm, { roughness: 0.28, metalness: 0 }),
      mBand = mat(col.armJoint, { roughness: 0.45 }),
      mSeam = mat(0xc9ccd0, { roughness: 0.4 }),
      mSpine = mat(col.spine, { roughness: 0.32, metalness: 0 }),
      mGrip = mat(col.gripper, { roughness: 0.55, metalness: 0.1 }),
      mOrange = mat(0xe8590c, { roughness: 0.4 }),
      mRed = mat(0xd62828),
      mLens = mat(0x0a0a0a, { roughness: 0.1, metalness: 0.6 }),
      mSilver = mat(0xb4b9bf, { roughness: 0.22, metalness: 0.85 }),
      mLed = new THREE.MeshBasicMaterial({ color: new THREE.Color(0x66e0ff).convertSRGBToLinear() });
    // Lochblech des Decks (Raster 25 mm; UV der Extrusion in Metern → 0,4 m je Kachel)
    const perf = canvasTex(256, 256, (ctx, w, h) => {
      ctx.fillStyle = '#' + col.plate.toString(16).padStart(6, '0');
      ctx.fillRect(0, 0, w, h);
      ctx.fillStyle = '#7d838a';
      for (let i = 0; i < 16; i++)
        for (let j = 0; j < 16; j++) {
          ctx.beginPath();
          ctx.arc((i + 0.5) * 16, (j + 0.5) * 16, 3.2, 0, 2 * Math.PI);
          ctx.fill();
        }
    });
    perf.wrapS = perf.wrapT = THREE.RepeatWrapping;
    perf.repeat.set(2.5, 2.5);
    const mDeck = mat(0xffffff, { roughness: 0.45, metalness: 0.35, map: perf });
    // Lüftungsgitter (Punktraster) für das Sockelgehäuse der Spine
    const vent = canvasTex(128, 256, (ctx) => {
      ctx.fillStyle = '#9aa0a6';
      for (let i = 0; i < 8; i++)
        for (let j = 0; j < 16; j++) {
          ctx.beginPath();
          ctx.arc((i + 0.5) * 16, (j + 0.5) * 16, 3, 0, 2 * Math.PI);
          ctx.fill();
        }
    });
    const logo = canvasTex(512, 64, (ctx, w, h) => {
      ctx.fillStyle = '#3a3e44';
      ctx.beginPath();
      ctx.arc(30, h / 2, 24, 0, 2 * Math.PI);
      ctx.fill();
      ctx.textBaseline = 'middle';
      ctx.fillStyle = '#f1f2f4';
      ctx.font = '700 28px system-ui, sans-serif';
      ctx.fillText('F', 21, h / 2 + 1);
      ctx.fillStyle = '#3a3e44';
      ctx.font = '700 34px system-ui, sans-serif';
      ctx.fillText('FRANKA ROBOTICS', 66, h / 2 + 2);
    });
    robot.mats = { mShell, mBlack, mArm, mBand };
    const t = C.tmr;
    // --- TMR ---
    const root = new THREE.Group();
    root.name = 'TMR';
    // anthrazitfarbener Unterbau auf dunklem Sockel, schwarzes Trennband, weißes Oberteil, Lochblech-Deck
    root.add(roundBox(t.L - 0.02, t.W - 0.02, 0.03, 0.04, mBlack, 0.008));
    root.add(roundBox(t.L, t.W, 0.165, 0.045, mBase, 0.035));
    root.add(roundBox(t.L - 0.012, t.W - 0.012, 0.022, 0.05, mBlack, 0.205));
    root.add(roundBox(t.L - 0.004, t.W - 0.004, 0.118, 0.055, mShell, 0.227));
    root.add(roundBox(t.L - 0.05, t.W - 0.05, 0.004, 0.04, mDeck, 0.345));
    // Fahrwerk nach tmrv0_2.xacro: zwei lenkbare ARGO-Antriebe (Rad r = 50 mm, Lenkung um z) und zwei Lenkrollen (r = 30 mm)
    const mTire = mat(0x0c0c0c, { roughness: 0.9 });
    robot.drives = t.drives.map((d) => {
      const g = new THREE.Group();
      g.position.set(d.x, d.y, t.driveR);
      const wheel = new THREE.Mesh(new THREE.CylinderGeometry(t.driveR, t.driveR, 0.04, 28), mTire); // Achse entlang y
      g.add(wheel);
      wheel.add(boxM(0.012, 0.004, 0.03, mat(0xc89a33), 0, 0.021, 0.022)); // Markierung auf der Radflanke (zeigt Drehung)
      root.add(g);
      return { g, wheel, angle: 0 };
    });
    for (const [x, y] of t.casters) {
      const cw = new THREE.Mesh(new THREE.CylinderGeometry(t.casterR, t.casterR, 0.015, 20), mTire);
      cw.position.set(x - 0.035, y, t.casterR);
      root.add(cw);
    }
    // Not-Halt-Taster (roter Pilztaster auf gelbem Ring) an den Ecken des weißen Oberteils: vorn rechts und hinten links,
    // Achse diagonal nach außen (nach Herstellerbildern)
    const mYellow = mat(0xf2c200, { roughness: 0.45 });
    const shellR = 0.055 + 0.006; // Eckradius + Fase des Oberteils
    for (const [sx, sy] of [
      [1, -1],
      [-1, 1],
    ]) {
      const cx = sx * (t.L / 2 - 0.002 - 0.055),
        cy = sy * (t.W / 2 - 0.002 - 0.055);
      const ux = sx / Math.SQRT2,
        uy = sy / Math.SQRT2,
        z = 0.288;
      const at = (d) => [cx + ux * (shellR + d), cy + uy * (shellR + d), z];
      root.add(cylAB(0.026, at(-0.004), at(0.006), mYellow)); // gelber Ring
      root.add(cylAB(0.016, at(0.004), at(0.016), mRed)); // Pilz
      root.add(cylAB(0.019, at(0.014), at(0.022), mRed)); // Kappe
    }
    // Hauptschalter (Ein/Aus, roter Drehschalter) stirnseitig vorn am Unterbau unter den Armen, etwas links der Mitte:
    // Rosette mit Drehgriff
    const sy0 = 0.07,
      fx = t.L / 2;
    root.add(cylAB(0.042, [fx - 0.01, sy0, 0.12], [fx + 0.004, sy0, 0.12], mBlack));
    root.add(cylAB(0.036, [fx, sy0, 0.12], [fx + 0.014, sy0, 0.12], mRed));
    const knob = boxM(0.03, 0.07, 0.018, mRed, fx + 0.028, sy0, 0.12); // Griffleiste
    knob.rotation.x = Math.PI / 5;
    root.add(knob);
    root.add(cylAB(0.012, [fx + 0.012, sy0, 0.12], [fx + 0.045, sy0, 0.12], mRed)); // Nabe
    root.add(boxM(0.13, 0.01, 0.045, mBlack, -0.06, -t.W / 2 - 0.001, 0.12));
    for (const dx of [-0.035, 0, 0.035]) root.add(cylAB(0.007, [-0.06 + dx, -t.W / 2 - 0.005, 0.12], [-0.06 + dx, -t.W / 2 - 0.008, 0.12], mSilver));
    // Schriftzug auf beiden Längsseiten des Oberteils
    root.add(sidePlane(0.38, 0.0475, logo, -0.08, -t.W / 2 - 0.004, 0.292));
    root.add(sidePlaneL(0.38, 0.0475, logo, -0.08, -t.W / 2 - 0.004, 0.292));
    // SICK nanoScan3: im Unterbau integriert, dunkle Sensorfenster an den Ecken vorn links / hinten rechts
    // Sensorfenster in der abgeschrägten Ecke vor dem Scanner (Scanner selbst bei 0,3275 | 0,2175 m im Gehäuse)
    for (const L of C.lidar) {
      const g = new THREE.Group();
      g.add(boxM(0.06, 0.09, 0.055, mLens));
      g.position.set(L.x + Math.cos(L.yaw) * 0.085, L.y + Math.sin(L.yaw) * 0.085, L.z);
      g.rotation.z = L.yaw;
      root.add(g);
    }
    // RealSense D455 an allen vier Seiten (Montagepunkte aus tmrv0_2.xacro: vorn/hinten im Oberteil, seitlich im Unterbau)
    for (const k of ['front', 'rear', 'left', 'right']) {
      const cm = C.cams[k];
      const g = new THREE.Group();
      g.add(boxM(0.026, 0.124, 0.029, mBlack, 0.006, 0, 0));
      for (const yy of [-0.045, 0.045]) g.add(boxM(0.004, 0.012, 0.012, mLens, 0.02, yy, 0));
      g.position.set(cm.x, cm.y, cm.z);
      g.rotation.z = cm.yaw;
      root.add(g);
    }
    // Bedienleiste hinten auf dem Deck, Status-LED vorn
    root.add(boxM(0.05, 0.3, 0.01, mBlack, -t.L / 2 + 0.06, 0, 0.354));
    root.add(boxM(0.03, 0.07, 0.004, mLed, t.L / 2 - 0.045, 0, 0.352));
    robot.procTmr = root.children.slice(); // vereinfachte Geometrie (wird durch das CAD-Modell ersetzt)
    // --- Franka Spine (Säule fest, Schlitten fährt mit dem Hub) ---
    const sc = C.spine.col;
    const colM = roundBox(sc.w, sc.d, sc.top - t.H - 0.02, 0.035, mSpine, t.H);
    colM.position.x = sc.x;
    root.add(colM);
    const cap = roundBox(sc.w - 0.012, sc.d - 0.012, 0.01, 0.03, mat(0xd3d6da, { roughness: 0.4 }), sc.top - 0.02);
    cap.position.x = sc.x;
    root.add(cap);
    // Sockelgehäuse hinten unten mit Lüftungsgittern an den Seiten
    const hx = sc.x - sc.w / 2 + 0.01,
      hh = 0.48;
    const sock = roundBox(0.14, sc.d, hh, 0.03, mSpine, t.H);
    sock.position.x = hx;
    root.add(sock);
    root.add(sidePlane(0.06, 0.22, vent, hx - 0.03, -sc.d / 2 - 0.008, t.H + hh / 2));
    root.add(sidePlaneL(0.06, 0.22, vent, hx - 0.03, -sc.d / 2 - 0.008, t.H + hh / 2));
    // Linearführung vorn: schwarze Nut mit zwei Laufschienen
    const gz0 = t.H + 0.03,
      gz1 = sc.top - 0.07;
    root.add(boxM(0.012, 0.11, gz1 - gz0, mBlack, sc.x + sc.w / 2 + 0.002, 0, (gz0 + gz1) / 2));
    for (const yy of [-0.035, 0.035]) root.add(boxM(0.01, 0.012, gz1 - gz0, mSilver, sc.x + sc.w / 2 + 0.008, yy, (gz0 + gz1) / 2));
    // Schlitten (Ursprung = mount_link: x = 405 mm, z = 450 mm + Hub): Gleitstück, weißes FR3-Duo-Montagekit mit Abdeckung,
    // Kopf (fr3_duo_head, 167 mm über mount_link) mit ZED Mini am Kameramontagepunkt (49,8 | −20 | 234,5) mm, 41° nach unten
    robot.procSpine = root.children.slice(robot.procTmr.length);
    const mx = C.spine.x0 + C.spine.slideX;
    const carriage = new THREE.Group();
    carriage.add(boxM(0.03, 0.1, 0.26, mBlack, sc.x + sc.w / 2 + 0.018, 0, -0.03));
    const kit = roundBox(0.2, 0.25, 0.1, 0.05, mShell, -0.035);
    kit.position.x = mx;
    carriage.add(kit);
    const cover = roundBox(0.17, 0.2, 0.045, 0.05, mShell, 0.065);
    cover.position.x = mx + 0.002;
    carriage.add(cover);
    carriage.add(boxM(0.12, 0.16, 0.012, mat(0xd3d6da), mx, 0, -0.04));
    const hc = C.cams.head;
    const mast = cylZ(0.014, 0.11, hc.z - 0.01, mSilver);
    mast.position.set(mx + 0.012, -0.016, 0);
    carriage.add(mast);
    const flange = cylZ(0.03, 0.107, 0.125, mBlack);
    flange.position.set(mx + 0.012, -0.016, 0);
    carriage.add(flange);
    carriage.add(boxM(0.05, 0.024, 0.02, mBlack, mx + 0.03, -0.016, hc.z - 0.01));
    const zed = new THREE.Group();
    zed.add(boxM(0.03, 0.124, 0.027, mBlack, -0.01, 0, 0));
    for (const yy of [-0.032, 0.032]) zed.add(boxM(0.004, 0.016, 0.016, mLens, 0.006, yy, 0));
    zed.position.set(mx + hc.x, hc.y, hc.z);
    zed.rotation.y = hc.pitch;
    carriage.add(zed);
    root.add(carriage);
    robot.procCarriage = carriage.children.filter((o) => o !== zed); // ZED Mini ist nicht im Kopf-Mesh → bleibt sichtbar
    robot.carriage = carriage;
    robot.root = root;
    scene.add(root);
    root.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });

    // --- FR3-Arme: Gruppen je Frame (Weltmatrix direkt aus der Vorwärtskinematik) ---
    // weiß, abgerundete Gelenkgehäuse, feine Trennfugen; schwarzes Band nur an der Armbasis
    const seam = (r, z) => cylZ(r + 0.002, z - 0.002, z + 0.002, mSeam);
    for (const side of C.arms) {
      const A = { frames: [] };
      for (let i = 0; i <= 9; i++) {
        const g = fixed(new THREE.Group());
        scene.add(g);
        A.frames.push(g);
      }
      const F = A.frames;
      // Adapter und Basis (Glied 0) mit schwarzem Band
      F[0].add(cylZ(0.088, -0.03, 0.15, mArm));
      F[0].add(cylZ(0.091, 0.045, 0.08, mBand));
      // Glied 1 (bis Gelenk 2)
      F[1].add(capZ(0.08, -0.2, -0.03, mArm));
      F[1].add(seam(0.08, -0.17));
      // Gelenk 2 (Achse z2), Oberarm entlang −y2
      F[2].add(capZ(0.08, -0.1, 0.1, mArm));
      F[2].add(cylAB(0.066, [0, -0.04, 0], [0, -0.2, 0], mArm));
      // Gelenk 3 (Achse entlang Oberarm), Versatz a3 = 82,5 mm
      F[3].add(capZ(0.068, -0.14, 0.04, mArm));
      F[3].add(seam(0.066, -0.11));
      F[3].add(cylAB(0.062, [0, 0, 0], [0.0825, 0, 0], mArm));
      // Gelenk 4 (Ellbogen), Unterarm entlang +y4 mit Versatz −82,5 mm
      F[4].add(capZ(0.072, -0.095, 0.095, mArm));
      F[4].add(cylAB(0.06, [0, 0, 0], [-0.0825, 0, 0], mArm));
      F[4].add(cylAB(0.058, [-0.0825, 0.02, 0], [-0.0825, 0.25, 0], mArm));
      // Gelenk 5 (entlang Unterarm)
      F[5].add(capZ(0.06, -0.15, 0.03, mArm));
      F[5].add(seam(0.058, -0.12));
      // Gelenk 6 (Handgelenk), Versatz a7 = 88 mm
      F[6].add(capZ(0.062, -0.08, 0.08, mArm));
      F[6].add(cylAB(0.052, [0, 0, 0], [0.088, 0, 0], mArm));
      // Gelenk 7 und Edelstahl-Flanschring
      F[7].add(capZ(0.052, -0.06, 0.08, mArm));
      F[7].add(cylZ(0.047, 0.07, C.dFlange, mSilver));
      F[7].add(seam(0.047, 0.082));
      // Greifer Robotiq 2F-85 am Flansch (gedreht um z): Kupplung, Gehäuse, zwei Finger mit Gelenkplatten
      const grip = new THREE.Group();
      grip.rotation.z = C.gripper.rotZ;
      grip.add(cylZ(0.044, 0, 0.024, mGrip), cylZ(0.041, 0.024, 0.027, mBlack), cylZ(0.044, 0.027, 0.052, mGrip));
      grip.add(boxM(0.07, 0.1, 0.045, mGrip, 0, 0, 0.074));
      grip.add(boxM(0.05, 0.06, 0.012, mBlack, 0, 0, 0.1));
      const fingers = [];
      for (const sgn of [-1, 1]) {
        const fg = new THREE.Group();
        for (const xx of [-0.021, 0.021]) fg.add(boxM(0.007, 0.024, 0.06, mGrip, xx, sgn * 0.012, 0.125));
        for (const zz of [0.1, 0.15]) fg.add(cylAB(0.0045, [-0.027, sgn * 0.012, zz], [0.027, sgn * 0.012, zz], mSilver));
        fg.add(boxM(0.024, 0.012, 0.05, mGrip, 0, sgn * -0.006, 0.17));
        fg.add(boxM(0.02, 0.003, 0.04, mBlack, 0, sgn * -0.0125, 0.172));
        fg.userData.sgn = sgn;
        grip.add(fg);
        fingers.push(fg);
      }
      A.procGrip = grip.children.slice(); // vereinfachter Robotiq (ohne Handkamera) – bei geladenem CAD ausgeblendet
      A.grip = grip;
      // Handkamera RealSense D405 im weißen Gehäuse am Flanschring, Blick entlang der Werkzeugachse
      grip.add(boxM(0.045, 0.07, 0.034, mArm, -0.07, 0, -0.014));
      grip.add(boxM(0.03, 0.05, 0.003, mLens, -0.072, 0, 0.0045));
      grip.add(boxM(0.012, 0.006, 0.004, mBlack, -0.07, 0, -0.032));
      F[8].add(grip);
      A.fingers = fingers;
      A.proc = F.slice(0, 8).map((g) => g.children.slice()); // vereinfachte Glieder 0–7 (Greifer an F[8] bleibt)
      // TCP-Punkt
      const tcp = new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff8c1a, depthTest: false }));
      tcp.renderOrder = 5;
      F[9].add(tcp);
      A.tcp = tcp;
      // Koordinatensysteme
      A.axes = F.map((g, i) => {
        const ax = new THREE.AxesHelper(i === 9 ? 0.12 : 0.09);
        ax.material.depthTest = false;
        ax.renderOrder = 6;
        g.add(ax);
        return ax;
      });
      for (const g of F)
        g.traverse((o) => {
          if (o.isMesh && o !== tcp) o.castShadow = true;
        });
      // Arbeitsraum-Kugeln um J2
      const ws = new THREE.Group();
      ws.add(new THREE.Mesh(new THREE.SphereGeometry(C.reach, 40, 24), new THREE.MeshBasicMaterial({ color: side === 'L' ? 0x1c7ed6 : 0xe8590c, transparent: true, opacity: 0.07, depthWrite: false })));
      ws.add(new THREE.Mesh(new THREE.SphereGeometry(C.manip, 40, 24), new THREE.MeshBasicMaterial({ color: side === 'L' ? 0x1c7ed6 : 0xe8590c, transparent: true, opacity: 0.1, depthWrite: false })));
      scene.add(ws);
      A.ws = ws;
      robot.arms[side] = A;
    }
    // Basis-KS
    robot.baseAxes = new THREE.AxesHelper(0.5);
    robot.baseAxes.position.z = 0.4;
    robot.baseAxes.material.depthTest = false;
    root.add(robot.baseAxes);
  }

  // ------------------------------------------------------------------
  // CAD-Modell aus franka_description (Visual-Meshes, mit tools/dae2glb.js nach models/ umgewandelt)
  // TMR und Spine am base_link, Montagekit/Abdeckung/Kopf am Spine-Montagepunkt (Schlitten), link0–7 an den
  // Arm-Frames F[0]…F[7] (URDF-Gliedrahmen = Frames der Vorwärtskinematik). Der Robotiq-Greifer bleibt vereinfacht.
  // Ohne Webserver (file://) oder ohne models/ bleibt die vereinfachte Geometrie.
  // ------------------------------------------------------------------
  VW.cad = { state: 'aus', parts: [] };
  function loadCad() {
    if (!THREE.GLTFLoader || !location.protocol.startsWith('http')) {
      VW.cad.state = 'nicht verfügbar';
      return;
    }
    VW.cad.state = 'lädt';
    const loader = new THREE.GLTFLoader();
    const get = (f) => new Promise((res, rej) => loader.load('models/' + f, (g) => res(g.scene), undefined, rej));
    const files = ['tmrv0_2.glb', 'franka_spine.glb', 'fr3_duo_mount.glb', 'fr3_duo_cover.glb', 'franka_head.glb'].concat([0, 1, 2, 3, 4, 5, 6, 7].map((i) => 'fr3v2_1/link' + i + '.glb'));
    Promise.all(files.map(get))
      .then((sc) => {
        const [tmr, spine, mount, cover, head, ...links] = sc;
        const mx = C.spine.x0 + C.spine.slideX;
        const put = (obj, parent, x, y, z) => {
          obj.position.set(x || 0, y || 0, z || 0);
          obj.traverse((o) => {
            if (o.isMesh) {
              o.castShadow = true;
              o.receiveShadow = true;
            }
          });
          obj.userData.cad = true;
          parent.add(obj);
          VW.cad.parts.push(obj);
          return obj;
        };
        // Unterbau im Mesh tiefschwarz (0/0/0) – nach Herstellerbildern anthrazit wie die bisherige Basisfarbe
        tmr.traverse((o) => {
          if (o.isMesh && /Metal/.test(o.material.name)) o.material.color = new THREE.Color(C.colors.base).convertSRGBToLinear();
        });
        put(tmr, robot.root);
        put(spine, robot.root, C.spine.x0, 0, C.spine.z0);
        put(mount, robot.carriage, mx, 0, 0);
        put(cover, robot.carriage, mx, 0, 0.068);
        put(head, robot.carriage, mx, 0, 0.167);
        for (const side of C.arms) links.forEach((l, i) => put(side === 'L' ? l : l.clone(true), robot.arms[side].frames[i]));
        VW.cad.state = 'geladen';
        // Robotiq-CAD in der öffentlichen Demo nicht enthalten → vereinfachter Greifer
        applyCad();
        FD.emit('cad');
      })
      .catch((e) => {
        console.warn('CAD-Modell nicht geladen – vereinfachte Geometrie', e);
        VW.cad.state = 'nicht verfügbar';
      });
  }
  // ------------------------------------------------------------------
  // Robotiq 2F-85 aus den Hersteller-STEP-Daten (tools/robotiq2glb.py → models/robotiq_2f85.glb), Knoten im
  // Greifer-KS: base, R_/L_outer (Außenknöchel + Außenfinger, drehen um O), R_/L_inner (Innenknöchel, dreht um I),
  // R_/L_finger (Innenfinger + Kuppe, Parallelogramm: verschiebt sich um R(θ)·v − v, bleibt parallel).
  // Gelenkpunkte aus den Bohrungen des STEP (mm, rechte Seite; Ebene y_g = Öffnung, z_g = Greiferachse):
  // ------------------------------------------------------------------
  const RQ = { O: [30.6, 54.8], I: [12.7, 61.3], v: [37.2, 43.4], pad: 42.5, z0: 29.3, thClosed: 0.8015 };
  RQ.R = Math.hypot(RQ.v[0], RQ.v[1]);
  RQ.phi = Math.atan2(RQ.v[1], RQ.v[0]);
  /** Knöchelwinkel θ aus der Greiferöffnung w [m]: Innenfläche der Kuppe x = pad + v_x(cos θ − 1) − v_y sin θ = w/2 */
  RQ.theta = (w) => {
    const dx = FD.clamp(w, 0, C.gripper.stroke) * 500 - RQ.pad; // mm, ≤ 0
    return FD.clamp(Math.acos(FD.clamp((RQ.v[0] + dx) / RQ.R, -1, 1)) - RQ.phi, 0, RQ.thClosed);
  };
  function loadRobotiq(loader) {
    loader.load(
      'models/robotiq_2f85.glb',
      (g) => {
        for (const side of C.arms) {
          const A = robot.arms[side];
          const sc = side === 'L' ? g.scene : g.scene.clone(true);
          sc.traverse((o) => {
            if (o.isMesh) {
              o.castShadow = true;
              o.receiveShadow = true;
            }
          });
          // Kupplung Flansch → Greifergehäuse (Spalt 0 … 26 mm im Greifer-KS)
          const cpl = cylZ(0.039, 0, 0.026, new THREE.MeshStandardMaterial({ color: new THREE.Color(0x26282c).convertSRGBToLinear(), roughness: 0.5, metalness: 0.2 }));
          const grp = new THREE.Group();
          grp.add(sc, cpl);
          grp.userData.cad = true;
          A.grip.add(grp);
          VW.cad.parts.push(grp);
          const node = (n) => {
            const o = sc.getObjectByName(n);
            if (o) o.matrixAutoUpdate = false;
            return o;
          };
          A.rq = {};
          for (const s of ['R', 'L']) A.rq[s] = { outer: node(s + '_outer'), inner: node(s + '_inner'), finger: node(s + '_finger') };
        }
        applyCad();
      },
      undefined,
      (e) => console.warn('Robotiq-CAD nicht geladen – vereinfachter Greifer', e)
    );
  }
  const _m1 = new THREE.Matrix4(),
    _m2 = new THREE.Matrix4();
  /** Drehung um die Greifer-x-Achse durch den Punkt (y, z) [m] */
  function rotAbout(M, y, z, a) {
    M.makeTranslation(0, y, z);
    _m1.makeRotationX(a);
    _m2.makeTranslation(0, -y, -z);
    return M.multiply(_m1).multiply(_m2);
  }
  /** CAD-Greifer einer Seite auf die Öffnung w [m] stellen */
  function poseRobotiq(A, w) {
    if (!A.rq) return;
    const th = RQ.theta(w);
    const c = Math.cos(th),
      s = Math.sin(th);
    const dxy = [RQ.v[0] * (c - 1) - RQ.v[1] * s, RQ.v[0] * s + RQ.v[1] * (c - 1)]; // mm, Verschiebung der Kuppe (rechts)
    for (const [k, sg] of [
      ['R', 1],
      ['L', -1],
    ]) {
      const n = A.rq[k];
      if (n.outer) rotAbout(n.outer.matrix, (sg * RQ.O[0]) / 1000, (RQ.O[1] + RQ.z0) / 1000, sg * th);
      if (n.inner) rotAbout(n.inner.matrix, (sg * RQ.I[0]) / 1000, (RQ.I[1] + RQ.z0) / 1000, sg * th);
      if (n.finger) n.finger.matrix.makeTranslation(0, (sg * dxy[0]) / 1000, dxy[1] / 1000);
    }
  }

  /** CAD-Modell bzw. vereinfachte Geometrie anzeigen (Schalter „CAD“) */
  function applyCad() {
    const on = VW.show.cad && VW.cad.state === 'geladen';
    for (const o of VW.cad.parts) o.visible = on;
    for (const o of robot.procTmr.concat(robot.procSpine, robot.procCarriage)) o.visible = !on;
    for (const side of C.arms) for (const list of robot.arms[side].proc) for (const o of list) o.visible = !on;
    for (const side of C.arms) {
      const A = robot.arms[side];
      const rqOn = on && !!A.rq;
      for (const o of A.procGrip || []) o.visible = !rqOn;
    }
  }

  /** Halbtransparenter Geister-Arm (z. B. Führungsarm der Teleoperation); q = null blendet aus */
  const ghosts = {};
  /** Geister-Arm side mit Gelenkwinkeln q (null = ausblenden). key trennt mehrere Sätze (z. B. 'real' = Zustand des
   *  realen Roboters im Zwilling, türkis; 'prev' = Vorschau einer Zielkonfiguration, grau), color/opacity je Satz. */
  VW.setGhost = function (side, q, key, color, opacity) {
    const id = (key || 'real') + ':' + side;
    if (!ghosts[id]) {
      if (!q) return;
      const gm = new THREE.MeshBasicMaterial({ color: color == null ? 0x19b6ae : color, transparent: true, opacity: opacity == null ? 0.28 : opacity, depthWrite: false });
      ghosts[id] = robot.arms[side].frames.map((g) => {
        const c = fixed(new THREE.Group());
        g.children.forEach((ch) => {
          if (ch.isAxesHelper || ch === robot.arms[side].tcp) return;
          const cl = ch.clone(true);
          cl.traverse((o) => {
            if (o.isMesh) {
              o.material = gm;
              o.castShadow = false;
            }
          });
          c.add(cl);
        });
        scene.add(c);
        return c;
      });
      ghosts[id].side = side;
      ghosts[id].mat = gm;
    }
    ghosts[id].q = q;
    ghosts[id].forEach((g) => (g.visible = !!q));
  };
  /** Farbe eines Geister-Satzes ändern (z. B. Vorschau rot bei Kollision) */
  VW.ghostColor = function (side, key, color) {
    const G = ghosts[(key || 'real') + ':' + side];
    if (G) G.mat.color.setHex(color);
  };
  /** Basis-Pose eines Geister-Satzes (z. B. Vorschau einer Fahrt: Arme stehen auf der Zielpose); null = Ist-Pose */
  VW.ghostBase = function (side, key, pose) {
    const G = ghosts[(key || 'real') + ':' + side];
    if (G) G.base = pose || null;
  };
  /** Halbtransparente Silhouette der Basis (Unterbau, Spine-Säule, Umriss mit Richtungspfeil) in Pose
   *  pose = { x, y, th }; null blendet aus. Vorschau einer Fahrt im Reiter „FR3 Control“. */
  let baseGhost = null;
  VW.setBaseGhost = function (pose, color) {
    if (!baseGhost) {
      if (!pose) return;
      const mat = new THREE.MeshBasicMaterial({ color: 0x4b5563, transparent: true, opacity: 0.35, depthWrite: false });
      const lm = new THREE.LineBasicMaterial({ color: 0x4b5563, transparent: true, opacity: 0.95 });
      const g = new THREE.Group();
      const body = new THREE.Mesh(new THREE.BoxGeometry(C.tmr.L, C.tmr.W, C.tmr.H), mat);
      body.position.z = C.tmr.H / 2;
      g.add(body);
      const c = C.spine.col;
      const col = new THREE.Mesh(new THREE.BoxGeometry(c.w, c.d, c.top - C.tmr.H), mat);
      col.position.set(c.x, 0, (c.top + C.tmr.H) / 2);
      g.add(col);
      const hx = C.tmr.L / 2,
        hy = C.tmr.W / 2;
      const pts = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy], [-hx, -hy], [0, 0], [hx + 0.2, 0], [hx + 0.08, 0.08], [hx + 0.2, 0], [hx + 0.08, -0.08]];
      g.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], p[1], 0.02))), lm));
      g.mat = mat;
      g.lm = lm;
      scene.add(g);
      baseGhost = g;
    }
    baseGhost.visible = !!pose;
    if (!pose) return;
    baseGhost.position.set(pose.x, pose.y, 0);
    baseGhost.rotation.z = pose.th;
    if (color != null) {
      baseGhost.mat.color.setHex(color);
      baseGhost.lm.color.setHex(color);
    }
  };
  function syncGhosts() {
    const S = FD.sim;
    for (const id in ghosts) {
      const G = ghosts[id];
      if (!G.q) continue;
      const F = K.chain(G.side, G.q, S.spine.s, G.base || S.base);
      G.forEach((g, i) => setM(g, F[i]));
    }
  }

  // ------------------------------------------------------------------
  // Franka GELLO Duo: Führungsgerät, kinematisch gleich dem FR3 Duo (gleiche DH-Kette und Montagewinkel),
  // verkleinert; 3D-gedruckte Glieder dunkelgrau, Servos DYNAMIXEL XL330 schwarz, weiße Griffe mit Abzug.
  // Steht auf einem Bedienpult neben dem Roboter (fährt mit). Annahmen: Maßstab 1 : 2, Pulthöhe 0,74 m.
  // ------------------------------------------------------------------
  const GEL = { scale: 0.5, offset: [0.1, 1.15], tableH: 0.74, mountH: 0.12 };
  VW.GELLO = GEL;
  let gel = null;
  // Griff-Farbe: weiß (Greifer offen) → orange (Greifer geschlossen), linear im linearen Farbraum
  const GRIP_OPEN = new THREE.Color(0xf3f3f1).convertSRGBToLinear();
  const GRIP_CLOSED = new THREE.Color(0xff7a1a).convertSRGBToLinear();
  function boxAB(w, d, a, b, m) {
    const va = new THREE.Vector3(...a),
      vb = new THREE.Vector3(...b);
    const len = va.distanceTo(vb);
    const me = new THREE.Mesh(new THREE.BoxGeometry(w, len, d), m);
    me.position.copy(va).add(vb).multiplyScalar(0.5);
    me.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), vb.clone().sub(va).normalize());
    me.castShadow = true;
    return me;
  }
  function buildGello() {
    const m = (hex, o) => new THREE.MeshStandardMaterial(Object.assign({ color: new THREE.Color(hex).convertSRGBToLinear(), roughness: 0.6, metalness: 0.05 }, o || {}));
    const mPrint = m(0x3a3d42),
      mRib = m(0x4a4e55),
      mServo = m(0x141517, { roughness: 0.4 }),
      mWhite = m(0xf3f3f1, { roughness: 0.35 }),
      mDesk = m(0xc9b49a, { roughness: 0.7 }),
      mLeg = m(0x8a9096, { metalness: 0.6, roughness: 0.35 }),
      mUsb = m(0x2d6cdf);
    const holes = canvasTex(256, 256, (ctx, w, h) => {
      ctx.fillStyle = '#16171a';
      ctx.fillRect(0, 0, w, h);
      ctx.fillStyle = '#5b6068';
      for (let i = 0; i < 12; i++)
        for (let j = 0; j < 12; j++) {
          ctx.beginPath();
          ctx.arc((i + 0.5) * (w / 12), (j + 0.5) * (h / 12), 5, 0, 2 * Math.PI);
          ctx.fill();
        }
    });
    const mPlate = m(0xffffff, { map: holes, roughness: 0.7 });
    const root = new THREE.Group();
    root.name = 'GELLO Duo';
    const H = GEL.tableH;
    // Bedienpult
    root.add(boxM(0.8, 0.7, 0.03, mDesk, 0, 0, H - 0.015));
    for (const [x, y] of [
      [0.36, 0.31],
      [-0.36, 0.31],
      [0.36, -0.31],
      [-0.36, -0.31],
    ])
      root.add(boxM(0.035, 0.035, H - 0.03, mLeg, x, y, (H - 0.03) / 2));
    // Lochplatte (Table Base Mount Duo) mit zwei OpenRB-150 an den oberen Ecken
    root.add(boxM(0.24, 0.3, 0.01, mPlate, 0, 0, H + 0.005));
    for (const sy of [-1, 1]) {
      root.add(boxM(0.066, 0.025, 0.012, m(0x1d6b3a), -0.08, sy * 0.13, H + 0.016));
      root.add(boxM(0.012, 0.01, 0.006, mUsb, -0.118, sy * 0.13, H + 0.018));
    }
    // skalierte Kette: Ursprung = Montagepunkt (entspricht mount_link des Roboters)
    const sg = new THREE.Group();
    sg.scale.setScalar(GEL.scale);
    sg.position.z = H + 0.01 + GEL.mountH;
    root.add(sg);
    const zb = -GEL.mountH / GEL.scale;
    sg.add(boxM(0.16, 0.22, -zb, mPrint, -0.02, 0, zb / 2));
    // Gelenkachsen-Abstände aus der DH-Kette (Ursprung von KS i+1 in KS i)
    const next = C.dh.map((p) => [p.a, -Math.sin(p.alpha) * p.d, Math.cos(p.alpha) * p.d]);
    const arms = {};
    for (const side of C.arms) {
      const F = [];
      for (let i = 0; i <= 8; i++) {
        const g = fixed(new THREE.Group());
        sg.add(g);
        F.push(g);
      }
      // Glieder als Fachwerkträger (zwei Gurte mit Steg), Servos an den Gelenken
      for (let i = 0; i < 7; i++) {
        const p = next[i];
        const len = Math.hypot(...p);
        if (len > 0.02) {
          F[i].add(boxAB(0.07, 0.035, [0, 0, 0], p, mPrint));
          F[i].add(boxAB(0.02, 0.06, [0, 0, 0], p, mRib));
        }
        F[i + 1].add(boxM(0.075, 0.1, 0.085, mServo, 0, 0, 0));
      }
      F[0].add(boxM(0.11, 0.11, 0.06, mPrint, 0, 0, 0.03));
      // Flansch: Servo des Griffs, weißer Griff, Abzug (dreht mit der Griffstellung)
      F[7].add(boxAB(0.06, 0.06, [0, 0, 0], [0, 0, C.dFlange], mPrint));
      const handle = new THREE.Group();
      handle.add(cylZ(0.045, 0.0, 0.03, mServo));
      // Griff: eigenes Material je Arm, Farbe folgt der Griffstellung (weiß = offen … orange = geschlossen)
      const mGrip = mWhite.clone();
      handle.add(cylZ(0.042, 0.03, 0.33, mGrip));
      // Abzug auf der −x-Seite des Flanschs (KS 8, spiegelsymmetrisch): zeigt in der Ruhepose nach innen
      // zur Basis bzw. zu den Controllern (wie am Gerät)
      const trig = new THREE.Group();
      trig.position.set(-0.05, 0, 0.05);
      trig.add(boxM(0.018, 0.04, 0.13, mServo, -0.035, 0, 0.06));
      handle.add(trig);
      F[8].add(handle);
      for (const g of F) g.traverse((o) => o.isMesh && (o.castShadow = true));
      arms[side] = { F, trig, mGrip };
    }
    const lab = label('Franka GELLO Duo', '#7fe0d8');
    lab.position.set(0, 0, H + 0.62);
    root.add(lab);
    root.visible = false;
    scene.add(root);
    // Montage der Arm-Basen relativ zum Montagepunkt (wie fr3_duo_mount): ⁿT_Basis = T_mount⁻¹ · T_Basis
    const Tm = M4.inv(K.mountT(0));
    gel = { root, sg, arms, Tbase: { L: M4.mul(Tm, K.armBase('L', 0)), R: M4.mul(Tm, K.armBase('R', 0)) }, lab };
  }
  /** Weltpose des GELLO-Pults (neben dem Roboter, fährt mit) */
  VW.gelloPose = function () {
    const b = FD.sim.base;
    const c = Math.cos(b.th),
      s = Math.sin(b.th);
    const [ox, oy] = GEL.offset;
    return { x: b.x + c * ox - s * oy, y: b.y + s * ox + c * oy, th: b.th };
  };
  function syncGello() {
    const G = FD.gello,
      U = FD.ui;
    if (!G) return;
    const inTab = U && U.activeTop === 'gello';
    // in der Demo standardmäßig ausgeblendet (umschaltbar über die Demo-Leiste)
    const demoOff = U && U.demoState && !U.demoState.gello;
    const on = G.opt.showGello && (inTab || G.source !== 'off') && !demoOff;
    if (on && !gel) buildGello();
    // Roboter im Reiter „Gello“ ausblendbar
    const robotOn = !inTab || G.opt.showRobot;
    if (robot.root.visible !== robotOn) {
      robot.root.visible = robotOn;
      for (const side of C.arms) robot.arms[side].frames.forEach((g) => (g.visible = robotOn));
    }
    if (!gel) return;
    gel.root.visible = on;
    gel.lab.visible = VW.show.labels;
    if (!on) return;
    const p = VW.gelloPose();
    gel.root.position.set(p.x, p.y, 0);
    gel.root.rotation.z = p.th;
    for (const side of C.arms) {
      const A = G.arms[side];
      const q = A.q || G.P.qcal[side];
      const F = K.armFK(q).map((T) => M4.mul(gel.Tbase[side], T));
      F.unshift(gel.Tbase[side]);
      const g = gel.arms[side];
      for (let i = 0; i <= 8; i++) setM(g.F[i], F[i]);
      const closed = 1 - (A.q ? FD.clamp(A.grip, 0, 1) : 1);
      g.trig.rotation.y = 0.5 * closed;
      g.mGrip.color.copy(GRIP_OPEN).lerp(GRIP_CLOSED, closed);
    }
  }

  // ------------------------------------------------------------------
  // Umgebung
  // ------------------------------------------------------------------
  function buildWorld() {
    const g = groups.world;
    while (g.children.length) g.remove(g.children[0]);
    const [x0, y0, x1, y1] = W.bounds;
    // Boden
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0 + 4, y1 - y0 + 4), new THREE.MeshStandardMaterial({ color: 0xd4d6d8, roughness: 0.9 }));
    floor.position.set((x0 + x1) / 2, (y0 + y1) / 2, 0);
    floor.receiveShadow = true;
    floor.name = 'floor';
    g.add(floor);
    const grid = new THREE.GridHelper(Math.ceil(Math.max(x1 - x0, y1 - y0)) + 4, Math.ceil(Math.max(x1 - x0, y1 - y0)) + 4, 0x9aa0a6, 0xb9bdc2);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(Math.round((x0 + x1) / 2), Math.round((y0 + y1) / 2), 0.001);
    grid.name = 'grid';
    g.add(grid);
    // Hindernisse
    for (const o of W.obstacles) {
      const transparent = o.kind === 'wall';
      const m = new THREE.MeshStandardMaterial({ color: o.color, roughness: 0.75, transparent, opacity: transparent ? 0.55 : 1 });
      const me = new THREE.Mesh(new THREE.BoxGeometry(o.w, o.d, o.z1 - o.z0), m);
      me.position.set(o.x, o.y, (o.z0 + o.z1) / 2);
      me.rotation.z = o.rot;
      me.castShadow = !transparent;
      me.receiveShadow = true;
      g.add(me);
    }
    // Ladestation: Wallbox-Anzeige und Ladepad (SEPA) auf dem Boden
    if (W.charger) {
      const d = W.charger.dock;
      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.5, 0.012), mat(0x5c6066));
      pad.position.set(d.x - Math.cos(d.th) * 0.2, d.y - Math.sin(d.th) * 0.2, 0.006);
      pad.rotation.z = d.th;
      g.add(pad);
      const led = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.12, 0.05), new THREE.MeshBasicMaterial({ color: 0x40c057 }));
      led.position.set(W.charger.x + Math.cos(d.th) * 0.0, W.charger.y, 0.8);
      g.add(led);
      robot.chargerLed = led;
    }
    // Beschriftungen
    groups.labels.clear();
    const done = {};
    for (const o of W.obstacles) {
      if (!o.label || done[o.label]) continue;
      done[o.label] = 1;
      const l = label(o.label);
      l.position.set(o.x, o.y, o.z1 + 0.2);
      groups.labels.add(l);
    }
    for (const [name, p] of Object.entries(W.places)) {
      const l = label('◎ ' + name, '#a5f3ef');
      l.scale.multiplyScalar(0.8);
      l.position.set(p.x, p.y, 0.05);
      groups.labels.add(l);
    }
    buildObjects();
    buildSlotMarks();
    // Person (dynamisches Hindernis)
    const pg = new THREE.Group();
    pg.add(cylZ(0.22, 0, 1.3, mat(0x4c6ef5)));
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.12, 20, 14), mat(0xf1c9a5));
    head.position.z = 1.5;
    pg.add(head);
    pg.visible = false;
    scene.add(pg);
    if (robot.person) scene.remove(robot.person);
    robot.person = pg;
    if (robot.chargerLed) robot.chargerLed.userData.keepColor = true;
    applyEnv();
    mapTexDirty = true;
  }
  // ------------------------------------------------------------------
  // Umgebung abdunkeln (Schalter ◐ neben dem Farbschema): Boden, Raster, Hindernisse/Möbel und Wände dunkler,
  // Roboter, Greifobjekte, Markierungen und Hilfsgrafik unverändert → besserer Kontrast zum weißen Roboter.
  // Farben sind hier lineare Werte (Hex ohne sRGB-Umrechnung), daher die kleinen Faktoren.
  // ------------------------------------------------------------------
  VW.envDark = false;
  const ENV_DIM = { floor: 0.075, grid: 0.3, obstacle: 0.22, wall: 0.3 };
  const HEMI_GROUND = [0x9aa0a6, 0x30343a];
  function applyEnv() {
    if (!groups.world) return;
    groups.world.traverse((o) => {
      const ms = o.material ? (Array.isArray(o.material) ? o.material : [o.material]) : [];
      for (const m of ms) {
        if (!m.color || o.userData.keepColor) continue;
        if (!m.userData.color0) m.userData.color0 = m.color.clone();
        const k = !VW.envDark ? 1 : o.name === 'floor' ? ENV_DIM.floor : o.isLineSegments ? ENV_DIM.grid : m.transparent ? ENV_DIM.wall : ENV_DIM.obstacle;
        m.color.copy(m.userData.color0).multiplyScalar(k);
      }
    });
    if (VW.hemi) VW.hemi.groundColor.setHex(HEMI_GROUND[VW.envDark ? 1 : 0]);
  }
  VW.setEnvDark = function (on) {
    VW.envDark = !!on;
    applyEnv();
  };
  /** Hintergrund der Kamerabilder (Bild im Bild, SLAM-Kacheln) */
  const camBg = () => (VW.envDark ? 0x23272d : 0x9ea8b4);
  /** Farben der Sortierkennung (bei leerer Zuordnung grau) */
  const codeColors = (key) => {
    const cs = W.sortCode(key).map((c) => c[1]);
    return cs.length ? cs : [0x868e96];
  };
  /**
   * Farbkennung einer Sortierkiste: farbige Bänder außen am oberen Rand aller vier Wände, je Wand in so viele Abschnitte
   * geteilt, wie der Kiste Würfelfarben zugeordnet sind; dazu Buchstabe A/B auf den Längsseiten
   */
  function addBoxCode(me, o) {
    const [sx, sy, sz] = o.size;
    const cs = codeColors(o.sortKey);
    const band = 0.035,
      z = sz / 2 - 0.006 - band / 2;
    const cm = (i) => mat(cs[i], { roughness: 0.4 });
    for (const k of [-1, 1]) {
      // Längsseiten (entlang x, zwischen den Griffen) und Stirnseiten (unterhalb der Griffleiste)
      seg2(sx - 0.02, cs.length, (c, l, i) => me.add(boxM(l, 0.004, band, cm(i), c, k * (sy / 2 + 0.002), z)));
      seg2(sx - 0.1, cs.length, (c, l, i) => me.add(boxM(l, 0.016, 0.004, cm(i), c, (k * (sy - 0.012)) / 2, sz / 2 + 0.002))); // Oberkante (von oben sichtbar)
      seg2(sy - 0.02, cs.length, (c, l, i) => me.add(boxM(0.004, l, band * 0.8, cm(i), k * (sx / 2 + 0.002), c, z - 0.04)));
      // Kennbuchstabe
      const tag = textPlate(o.sortKey, 0.08, 0.08);
      tag.position.set(0, k * (sy / 2 + 0.003), -0.02);
      tag.rotation.set(Math.PI / 2, k > 0 ? Math.PI : 0, 0);
      me.add(tag);
    }
  }
  /** flaches Textschild (Ebene), Text dunkel auf hell */
  function textPlate(text, w, h, bg, fg) {
    const cv = document.createElement('canvas');
    cv.width = Math.round(256 * (w / h));
    cv.height = 256;
    const ctx = cv.getContext('2d');
    ctx.fillStyle = bg || '#f1f3f5';
    ctx.fillRect(0, 0, cv.width, cv.height);
    ctx.fillStyle = fg || '#212529';
    ctx.font = '700 170px system-ui, sans-serif';
    const fit = Math.min(1, (cv.width * 0.92) / ctx.measureText(text).width); // langer Text: Schrift verkleinern
    ctx.font = `700 ${Math.floor(170 * fit)}px system-ui, sans-serif`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, cv.width / 2, cv.height / 2 + 8);
    const tex = new THREE.CanvasTexture(cv);
    tex.anisotropy = 4;
    return new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.6 }));
  }
  /**
   * Markierte Regalplätze: Bodenmarkierung (Klebeband-Rahmen) in den Farben der zugeordneten Kiste, Kennschild an der
   * Bodenvorderkante; nicht zugeordnete Plätze weiß. Neu aufbauen nach Änderung der Zuordnung (VW.refreshSort)
   */
  function buildSlotMarks() {
    if (!groups.marks) {
      groups.marks = new THREE.Group();
      scene.add(groups.marks);
    }
    const g = groups.marks;
    while (g.children.length) g.remove(g.children[0]);
    for (const sl of W.slots || []) {
      const key = ['A', 'B'].find((k) => W.sort.slot[k] === sl.name);
      const cs = key ? codeColors(key) : [0xf8f9fa];
      const m = new THREE.Group();
      m.position.set(sl.p[0], sl.p[1], sl.p[2]);
      m.rotation.z = sl.yaw;
      const [w, d] = sl.size,
        t = 0.02;
      // Rahmen: lokale x = Regalbreite, lokale −y = Vorderkante
      const tape = (x, y, lw, ld, i) => m.add(boxM(lw, ld, 0.003, mat(cs[i % cs.length], { roughness: 0.5 }), x, y, 0.0015));
      for (const k of [-1, 1]) {
        seg2(w, cs.length, (c, l, i) => tape(c, k * (d / 2 - t / 2), l, t, i));
        seg2(d - 2 * t, cs.length, (c, l, i) => tape(k * (w / 2 - t / 2), c, t, l, i));
      }
      // Kennschild an der Bodenvorderkante (vor dem Boden, unterhalb der Oberkante)
      const front = -0.2; // Platzmitte liegt 0,2 m hinter der Bodenvorderkante (world.js)
      seg2(w * 0.8, cs.length, (c, l, i) => m.add(boxM(l, 0.004, 0.03, mat(cs[i], { roughness: 0.4 }), c, front - 0.003, -0.036)));
      const tag = textPlate(sl.short + (key ? ' · Kiste ' + key : ' · frei'), 0.3, 0.06);
      tag.position.set(0, front - 0.006, -0.088);
      tag.rotation.set(Math.PI / 2, 0, 0);
      m.add(tag);
      g.add(m);
    }
  }
  function seg2(len, n, fn) {
    for (let i = 0; i < n; i++) fn(-len / 2 + (len * (i + 0.5)) / n, len / n, i);
  }
  VW.refreshSort = function () {
    buildSlotMarks();
    buildObjects();
  };

  function buildObjects() {
    const g = groups.objects;
    while (g.children.length) g.remove(g.children[0]);
    for (const o of W.objects) {
      let me;
      const m = mat(o.color, { roughness: 0.45 });
      if (o.kind === 'cube') me = new THREE.Mesh(new THREE.BoxGeometry(...o.size), m);
      else if (o.kind === 'cyl' || o.kind === 'bottle') {
        me = new THREE.Group();
        const r = o.size[0] / 2;
        if (o.kind === 'bottle') {
          me.add(cylZ(r, -o.size[2] / 2, o.size[2] / 6, m));
          me.add(cylZ(r * 0.45, o.size[2] / 6, o.size[2] / 2, m));
        } else me.add(cylZ(r, -o.size[2] / 2, o.size[2] / 2, m));
      } else if (o.kind === 'tray') {
        me = new THREE.Group();
        me.add(boxM(o.size[0] - 0.08, o.size[1], 0.012, m, 0, 0, -o.size[2] / 2 + 0.006));
        for (const sy of [-1, 1]) me.add(boxM(o.size[0] - 0.08, 0.012, 0.035, m, 0, (sy * o.size[1]) / 2, -o.size[2] / 2 + 0.02));
        // Griffe an den Stirnseiten (Greifpunkte)
        for (const sx of [-1, 1]) {
          me.add(boxM(0.012, o.size[1], 0.035, m, sx * (o.size[0] / 2 - 0.045), 0, -o.size[2] / 2 + 0.02));
          me.add(boxM(0.02, 0.16, 0.02, mat(0x212529), sx * (o.size[0] / 2 - 0.02), 0, 0));
          for (const sy of [-0.07, 0.07]) me.add(boxM(0.03, 0.012, 0.02, m, sx * (o.size[0] / 2 - 0.035), sy, 0));
        }
      } else if (o.kind === 'box') {
        // offene Transportkiste: Boden, vier Wände, Griffleisten oben an den Stirnseiten (Greifpunkte), Inhalt als Last
        me = new THREE.Group();
        const [sx, sy, sz] = o.size,
          t = 0.012;
        me.add(boxM(sx, sy, t, m, 0, 0, -sz / 2 + t / 2));
        for (const k of [-1, 1]) {
          me.add(boxM(sx, t, sz, m, 0, (k * (sy - t)) / 2, 0));
          me.add(boxM(t, sy, sz - 0.03, m, (k * (sx - t)) / 2, 0, -0.015));
          me.add(boxM(0.02, 0.16, 0.02, mat(0x212529), k * (sx / 2 - 0.02), 0, sz / 2 - 0.012));
          for (const ky of [-1, 1]) me.add(boxM(0.04, (sy - 0.16) / 2, 0.03, m, k * (sx / 2 - 0.02), (ky * (sy + 0.16)) / 4, sz / 2 - 0.015));
        }
        if (o.sortKey) addBoxCode(me, o);
        const load = mat(0xadb5bd, { roughness: 0.7 });
        if (!o.empty) me.add(boxM(sx * 0.4, sy * 0.7, sz * 0.5, load, -sx * 0.18, 0, -sz / 4 + t));
        if (!o.empty) me.add(boxM(sx * 0.35, sy * 0.55, sz * 0.35, load, sx * 0.2, 0, -sz / 3 + t));
      }
      fixed(me);
      me.traverse((x) => {
        if (x.isMesh) {
          x.castShadow = true;
          x.receiveShadow = true;
        }
      });
      me.userData.obj = o;
      g.add(me);
    }
  }

  // ------------------------------------------------------------------
  // Overlays
  // ------------------------------------------------------------------
  const ov = {};
  function lineMat(color, o) {
    return new THREE.LineBasicMaterial(Object.assign({ color, transparent: true, depthTest: true }, o || {}));
  }
  function buildOverlays() {
    // Lidar-Punkte und Strahlen
    ov.lidarPts = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xe03131, size: 0.045, sizeAttenuation: true }));
    ov.rays = new THREE.LineSegments(new THREE.BufferGeometry(), lineMat(0xff6b6b, { opacity: 0.18 }));
    // Partikel (Pfeile)
    ov.particles = new THREE.LineSegments(new THREE.BufferGeometry(), lineMat(0x7048e8, { opacity: 0.85 }));
    // Pfade
    ov.path = new THREE.Line(new THREE.BufferGeometry(), lineMat(0x2f9e44, { linewidth: 2 }));
    ov.rawPath = new THREE.Line(new THREE.BufferGeometry(), lineMat(0x2f9e44, { opacity: 0.35 }));
    ov.search = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xae3ec9, size: 0.035, transparent: true, opacity: 0.35 }));
    ov.look = new THREE.Mesh(new THREE.SphereGeometry(0.035, 12, 8), new THREE.MeshBasicMaterial({ color: 0x2f9e44 }));
    ov.trace = new THREE.Line(new THREE.BufferGeometry(), lineMat(0x1c7ed6, { opacity: 0.8 }));
    ov.traceL = new THREE.Line(new THREE.BufferGeometry(), lineMat(0x1c7ed6));
    ov.traceR = new THREE.Line(new THREE.BufferGeometry(), lineMat(0xe8590c));
    // Ziel-Marker
    ov.goal = new THREE.Group();
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.16, 0.22, 32), new THREE.MeshBasicMaterial({ color: 0x2f9e44, side: THREE.DoubleSide, transparent: true, opacity: 0.85 }));
    ring.position.z = 0.01;
    ov.goal.add(ring);
    const arrowG = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0.012), new THREE.Vector3(0.45, 0, 0.012)]);
    ov.goal.add(new THREE.Line(arrowG, lineMat(0x2f9e44)));
    const fp = footprintLine(0x2f9e44, 0.6);
    ov.goal.add(fp);
    ov.goal.visible = false;
    // Schätzposen (AMCL blau, Odometrie orange)
    ov.ghostAmcl = footprintLine(0x7048e8, 0.95, true);
    ov.ghostOdom = footprintLine(0xf08c00, 0.95, true);
    // Sicherheitsfelder
    ov.fieldProt = footprintLine(0xe03131, 0.9);
    ov.fieldWarn = footprintLine(0xf2c400, 0.9);
    // Karte auf dem Boden
    ov.mapCanvas = document.createElement('canvas');
    ov.mapTex = new THREE.CanvasTexture(ov.mapCanvas);
    ov.mapTex.magFilter = THREE.NearestFilter;
    ov.map = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: ov.mapTex, transparent: true, opacity: 0.85, depthWrite: false }));
    ov.map.renderOrder = 1;
    ov.map.visible = false;
    // Erreichbarkeitskarte
    ov.reach = new THREE.Group();
    // Zielmarker für kartesische Vorgaben (verschiebbar)
    ov.target = new THREE.Group();
    const tm = new THREE.Mesh(new THREE.SphereGeometry(0.02, 16, 12), new THREE.MeshBasicMaterial({ color: 0x19b6ae }));
    ov.target.add(tm);
    const tax = new THREE.AxesHelper(0.1);
    ov.target.add(tax);
    ov.target.visible = false;
    // Wegpunkte der Mehrpunkt-Route (Scheibe mit Nummer, Pfeil = Ausrichtung, gestrichelte Verbindung)
    ov.route = new THREE.Group();
    for (const k of ['lidarPts', 'rays', 'particles', 'path', 'rawPath', 'search', 'look', 'trace', 'traceL', 'traceR', 'goal', 'ghostAmcl', 'ghostOdom', 'fieldProt', 'fieldWarn', 'map', 'reach', 'target', 'route']) scene.add(ov[k]);
    FD.on('route', () => (ov.routeDirty = true));
    ov.routeDirty = true;
    if (THREE.TransformControls) {
      ov.tc = new THREE.TransformControls(camera, renderer.domElement);
      ov.tc.setSize(0.7);
      ov.tc.addEventListener('dragging-changed', (e) => (controls.enabled = !e.value));
      ov.tc.addEventListener('objectChange', () => VW.onTargetMove && VW.onTargetMove(targetMatrix()));
      scene.add(ov.tc);
    }
  }
  /** Wegpunkt-Marker neu aufbauen (aktueller Zielpunkt orange, übrige blau) */
  function buildRoute() {
    ov.routeDirty = false;
    const g = ov.route;
    g.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) {
        if (o.material.map) o.material.map.dispose();
        o.material.dispose();
      }
    });
    g.clear();
    const RT = FD.nav.route;
    const pts = RT.pts;
    if (!pts.length) return;
    const line = pts.map((p) => new THREE.Vector3(p.x, p.y, 0.03));
    if (RT.loop && pts.length > 2) line.push(line[0].clone());
    if (line.length > 1) {
      const l = new THREE.Line(new THREE.BufferGeometry().setFromPoints(line), new THREE.LineDashedMaterial({ color: 0x1971c2, dashSize: 0.12, gapSize: 0.08, transparent: true, opacity: 0.9 }));
      l.computeLineDistances();
      g.add(l);
    }
    pts.forEach((p, i) => {
      const cur = RT.running && RT.cur === i;
      const sel = RT.sel === i;
      const col = cur ? 0xf08c00 : sel ? 0x339af0 : 0x1971c2;
      const m = new THREE.Group();
      m.position.set(p.x, p.y, 0);
      const disc = new THREE.Mesh(new THREE.CircleGeometry(0.11, 28), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.85, depthWrite: false }));
      disc.position.z = 0.012;
      m.add(disc);
      if (sel) {
        const ring = new THREE.Mesh(new THREE.RingGeometry(0.115, 0.145, 32), new THREE.MeshBasicMaterial({ color: 0x0b4f9c, transparent: true, opacity: 0.9, depthWrite: false }));
        ring.position.z = 0.013;
        m.add(ring);
      }
      // Richtungspfeil (Schaft + Spitze); am ausgewählten Punkt ist die Spitze ein Ziehgriff
      if (p.th != null || sel) {
        const th = p.th != null ? p.th : 0;
        const arrow = new THREE.Group();
        arrow.rotation.z = th;
        arrow.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0.016), new THREE.Vector3(RH.head0, 0, 0.016)]), lineMat(col, { opacity: p.th != null ? 1 : 0.4 })));
        const sh = new THREE.Shape();
        const hw = sel ? 0.075 : 0.05;
        sh.moveTo(RH.head0 + (sel ? 0.13 : 0.09), 0);
        sh.lineTo(RH.head0, hw);
        sh.lineTo(RH.head0, -hw);
        sh.closePath();
        const head = new THREE.Mesh(new THREE.ShapeGeometry(sh), new THREE.MeshBasicMaterial({ color: sel ? 0x0b4f9c : col, transparent: true, opacity: p.th != null ? 0.95 : 0.45, depthWrite: false, side: THREE.DoubleSide }));
        head.position.z = 0.017;
        arrow.add(head);
        m.add(arrow);
        // Drehknöpfe links/rechts des Punkts (↺ = gegen den Uhrzeigersinn, ↻ = im Uhrzeigersinn)
        if (sel) {
          for (const [sgn, glyph] of [
            [1, '↺'],
            [-1, '↻'],
          ]) {
            const b = new THREE.Mesh(new THREE.PlaneGeometry(2 * RH.btnR, 2 * RH.btnR), new THREE.MeshBasicMaterial({ map: glyphTex(glyph), transparent: true, depthWrite: false }));
            b.position.set(RH.btnD * Math.cos(th + (sgn * Math.PI) / 2), RH.btnD * Math.sin(th + (sgn * Math.PI) / 2), 0.018);
            m.add(b);
          }
        }
      }
      const lb = label(String(i + 1) + (/^P\d+$/.test(p.name) ? '' : ' ' + p.name), cur ? '#ffc078' : '#a5d8ff');
      lb.position.z = 0.3;
      m.add(lb);
      g.add(m);
    });
  }
  /** Abmessungen der Wegpunkt-Griffe (Boden, Meter) */
  const RH = { disc: 0.13, head0: 0.3, btnR: 0.065, btnD: 0.21 };
  /** runder Knopf mit Symbol als Textur */
  function glyphTex(glyph) {
    const cv = document.createElement('canvas');
    cv.width = cv.height = 128;
    const ctx = cv.getContext('2d');
    ctx.fillStyle = 'rgba(20,24,30,0.82)';
    ctx.beginPath();
    ctx.arc(64, 64, 60, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 6;
    ctx.stroke();
    ctx.fillStyle = '#ffffff';
    ctx.font = '600 84px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(glyph, 64, 70);
    const tex = new THREE.CanvasTexture(cv);
    tex.anisotropy = 4;
    return tex;
  }
  function footprintLine(color, opacity, arrow) {
    const hx = C.tmr.L / 2,
      hy = C.tmr.W / 2;
    const pts = [
      [-hx, -hy],
      [hx, -hy],
      [hx, hy],
      [-hx, hy],
      [-hx, -hy],
    ];
    if (arrow) pts.push([0, 0], [hx + 0.15, 0], [hx, 0.08], [hx + 0.15, 0], [hx, -0.08]);
    const g = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], p[1], 0.015)));
    const l = new THREE.Line(g, lineMat(color, { opacity }));
    l.visible = false;
    return l;
  }
  function setLine(line, pts, z) {
    const arr = new Float32Array(pts.length * 3);
    pts.forEach((p, i) => {
      arr[i * 3] = p[0];
      arr[i * 3 + 1] = p[1];
      arr[i * 3 + 2] = p.length > 2 ? p[2] : z || 0.02;
    });
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry();
    line.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
  }
  const targetMatrix = () => {
    ov.target.updateMatrix();
    const e = ov.target.matrix.elements; // spaltenweise
    const T = new Float64Array(16);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) T[i * 4 + j] = e[j * 4 + i];
    return T;
  };
  /** Zielmarker anzeigen und verschiebbar machen; cb(T) bei Änderung */
  VW.showTarget = function (T, cb, mode) {
    if (!T) {
      ov.target.visible = false;
      if (ov.tc) ov.tc.detach();
      VW.onTargetMove = null;
      return;
    }
    const m = new THREE.Matrix4().set(T[0], T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8], T[9], T[10], T[11], 0, 0, 0, 1);
    m.decompose(ov.target.position, ov.target.quaternion, ov.target.scale);
    ov.target.visible = true;
    VW.onTargetMove = cb;
    if (ov.tc) {
      ov.tc.attach(ov.target);
      ov.tc.setMode(mode || 'translate');
      ov.tc.setSpace('world');
    }
  };
  VW.setTargetMode = (m) => ov.tc && ov.tc.setMode(m);
  VW.targetVisible = () => ov.target.visible;

  /** Erreichbarkeitskarte als farbige Quadrate auf dem Boden */
  VW.showReach = function (rm) {
    const g = ov.reach;
    while (g.children.length) {
      const c = g.children.pop();
      if (c.geometry) c.geometry.dispose();
    }
    if (!rm) return;
    const geo = new THREE.PlaneGeometry(rm.step * 0.92, rm.step * 0.92);
    const im = new THREE.InstancedMesh(geo, new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.75, depthWrite: false }), rm.cells.length);
    const m = new THREE.Matrix4();
    const col = new THREE.Color();
    rm.cells.forEach((c, i) => {
      m.makeTranslation(c.x, c.y, 0.012);
      im.setMatrixAt(i, m);
      if (c.coll) col.set(0x495057);
      else if (c.w <= 0) col.set(0xc92a2a);
      else col.setHSL(0.08 + 0.28 * (c.w / (rm.wMax || 1)), 0.85, 0.48);
      im.setColorAt(i, col);
    });
    im.renderOrder = 2;
    g.add(im);
  };

  // Karte als Bodentextur: statische Belegung, Kostenkarte oder Kartierungsergebnis
  let mapTexDirty = true,
    mapVer = -1;
  VW.setMapMode = function (m) {
    VW.mapMode = m;
    mapTexDirty = true;
  };
  // SLAM-Karte des realen TMR (js/slam.js, Kartenrahmen = Welt der Simulation) als Bodentextur
  let tmrVer = -1;
  function updateTmrMap() {
    const m = FD.slam && FD.slam.map;
    ov.map.visible = !!m;
    if (!m || (m.version === tmrVer && !mapTexDirty)) return;
    tmrVer = m.version;
    mapTexDirty = false;
    const cv = ov.mapCanvas;
    cv.width = m.w;
    cv.height = m.h;
    const ctx = cv.getContext('2d');
    const img = ctx.createImageData(m.w, m.h);
    for (let j = 0; j < m.h; j++)
      for (let i = 0; i < m.w; i++) {
        const v = m.data[j * m.w + i];
        const o = ((m.h - 1 - j) * m.w + i) * 4;
        if (v < 0) continue; // unbekannt: durchsichtig
        const occ = v >= 65;
        img.data[o] = img.data[o + 1] = img.data[o + 2] = occ ? 20 : 250;
        img.data[o + 3] = occ ? 235 : 70;
      }
    ctx.putImageData(img, 0, 0);
    ov.mapTex.needsUpdate = true;
    ov.map.scale.set(m.w * m.res, m.h * m.res, 1);
    ov.map.position.set(m.ox + (m.w * m.res) / 2, m.oy + (m.h * m.res) / 2, 0.006);
  }
  // ------------------------------------------------------------------
  // Realer TMR (Schatten/Zwilling) mit SLAM-Karte: Die Pose der Simulation liegt dann im Kartenrahmen des Roboters
  // (Ursprung = Start von SLAM) – das virtuelle Szenario passt dazu nicht. Deshalb zeigt die 3D-Ansicht statt dessen
  // die reale Umgebung: SLAM-Karte als Boden, belegte Zellen als Wände, echte Scanpunkte; Szenario, Objekte und
  // Person sind ausgeblendet (die Simulation selbst bleibt unverändert).
  // ------------------------------------------------------------------
  const REAL_WALL_H = 0.5;
  let realEnvOn = false,
    realWallVer = -1;
  VW.realEnv = () => !!(FD.slam && FD.slam.mode() !== 'sim' && FD.slam.map && FD.slam.map.src === 'robot');
  function syncRealEnv() {
    const on = VW.realEnv();
    if (on !== realEnvOn) {
      realEnvOn = on;
      mapTexDirty = true;
      lastScanT = -1;
      groups.objects.visible = groups.labels.visible = !on;
      if (ov.walls) ov.walls.visible = on;
      if (!on) {
        for (const c of groups.world.children) c.visible = true;
        ov.lidarPts.visible = !!VW.show.lidar;
        ov.rays.visible = !!VW.show.rays;
      }
    }
    if (!on) return;
    for (const c of groups.world.children) c.visible = c.name === 'floor' || c.name === 'grid';
    const m = FD.slam.map;
    if (m.version === realWallVer && ov.walls) return;
    realWallVer = m.version;
    const cells = [];
    for (let j = 0; j < m.h; j++) for (let i = 0; i < m.w; i++) if (m.data[j * m.w + i] >= 65) cells.push(i, j);
    if (ov.walls) {
      scene.remove(ov.walls);
      ov.walls.dispose();
    }
    const n = cells.length / 2;
    ov.walls = new THREE.InstancedMesh(new THREE.BoxGeometry(m.res, m.res, REAL_WALL_H), new THREE.MeshStandardMaterial({ color: 0x8a919c, roughness: 0.8, transparent: true, opacity: 0.75 }), Math.max(1, n));
    ov.walls.count = n;
    const M = new THREE.Matrix4();
    for (let k = 0; k < n; k++) {
      M.makeTranslation(m.ox + (cells[2 * k] + 0.5) * m.res, m.oy + (cells[2 * k + 1] + 0.5) * m.res, REAL_WALL_H / 2);
      ov.walls.setMatrixAt(k, M);
    }
    ov.walls.instanceMatrix.needsUpdate = true;
    ov.walls.castShadow = false;
    scene.add(ov.walls);
  }
  /** echte Scanpunkte beider Lidare (FD.slam.scan, TMR-KS) in Weltkoordinaten */
  function realScanPoints(b) {
    const sc = FD.slam.scan;
    if (!sc || performance.now() - sc.t > 1000) return [];
    const c = Math.cos(b.th),
      s = Math.sin(b.th),
      out = [];
    for (const a of [sc.front, sc.rear])
      if (a) for (let i = 0; i < a.length; i += 2) out.push([b.x + c * a[i] - s * a[i + 1], b.y + s * a[i] + c * a[i + 1]]);
    return out;
  }

  function updateMap() {
    const g = W.grid;
    if (!g) return;
    if (VW.mapMode === 'tmr' || realEnvOn) return updateTmrMap();
    ov.map.visible = VW.mapMode !== 'off';
    if (!ov.map.visible) return;
    if (VW.mapMode === 'slam' && FD.mapping.version !== mapVer) mapTexDirty = true;
    if (!mapTexDirty) return;
    mapTexDirty = false;
    mapVer = FD.mapping.version;
    const cv = ov.mapCanvas;
    cv.width = g.nx;
    cv.height = g.ny;
    const ctx = cv.getContext('2d');
    const img = ctx.createImageData(g.nx, g.ny);
    const N = FD.nav;
    for (let j = 0; j < g.ny; j++)
      for (let i = 0; i < g.nx; i++) {
        const id = j * g.nx + i;
        const o = ((g.ny - 1 - j) * g.nx + i) * 4; // Bildzeile 0 = oben (max y)
        let r = 0,
          gg = 0,
          b = 0,
          a = 0;
        if (VW.mapMode === 'static') {
          if (g.scan[id]) (r = 20), (gg = 20), (b = 20), (a = 230);
          else if (g.nav[id]) (r = 120), (gg = 120), (b = 140), (a = 160);
        } else if (VW.mapMode === 'cost') {
          const c = N.costAt(i, j, null, g);
          if (c === Infinity) (r = 200), (gg = 40), (b = 60), (a = g.nav[id] ? 230 : 150);
          else if (c > 1) (r = 240), (gg = 140), (b = 0), (a = Math.min(160, 30 + ((c - 1) / N.cfg.wInfl) * 140));
        } else if (VW.mapMode === 'slam' && FD.mapping.lo) {
          const l = FD.mapping.lo[id];
          if (l !== 0) {
            const p = 1 - 1 / (1 + Math.exp(l));
            const v = Math.round(255 * (1 - p));
            r = gg = b = v;
            a = 200;
          }
        }
        img.data[o] = r;
        img.data[o + 1] = gg;
        img.data[o + 2] = b;
        img.data[o + 3] = a;
      }
    ctx.putImageData(img, 0, 0);
    ov.mapTex.needsUpdate = true;
    ov.map.scale.set(g.nx * g.res, g.ny * g.res, 1);
    ov.map.position.set(g.ox + (g.nx * g.res) / 2, g.oy + (g.ny * g.res) / 2, 0.006);
  }
  VW.mapDirty = () => (mapTexDirty = true);

  // ------------------------------------------------------------------
  // Init, Ansichten
  // ------------------------------------------------------------------
  VW.init = function (container) {
    el = container;
    THREE.Object3D.DefaultUp.set(0, 0, 1);
    renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.outputEncoding = THREE.sRGBEncoding;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.0;
    renderer.autoClear = false;
    el.appendChild(renderer.domElement);
    scene = new THREE.Scene();
    if (THREE.RoomEnvironment) {
      const pm = new THREE.PMREMGenerator(renderer);
      scene.environment = pm.fromScene(new THREE.RoomEnvironment(), 0.04).texture;
    }
    camera = new THREE.PerspectiveCamera(45, 1, 0.02, 200);
    camera.up.set(0, 0, 1);
    camera.position.set(3.5, -3.5, 3);
    pipCam = new THREE.PerspectiveCamera(60, 4 / 3, 0.01, 60);
    pipCam.up.set(0, 0, 1);
    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0, 0.7);
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;
    controls.maxPolarAngle = Math.PI * 0.495;
    // Folgekamera mit der Maus drehen/zoomen: während des Ziehens nicht nachführen, danach den neuen Versatz
    // (Kamera und Blickpunkt im Roboter-KS) übernehmen – die Kamera folgt dann aus der gewählten Perspektive
    controls.addEventListener('start', () => (followDrag = true));
    controls.addEventListener('end', () => {
      followDrag = false;
      if (VW.viewName !== 'folgen') return;
      const b = FD.sim.base,
        c = Math.cos(b.th),
        s = Math.sin(b.th);
      const rel = (v) => new THREE.Vector3(c * (v.x - b.x) + s * (v.y - b.y), -s * (v.x - b.x) + c * (v.y - b.y), v.z);
      followOffset = rel(camera.position);
      followTarget = rel(controls.target);
    });
    VW.hemi = new THREE.HemisphereLight(0xffffff, 0x9aa0a6, 0.45);
    scene.add(VW.hemi);
    const sun = new THREE.DirectionalLight(0xffffff, 0.9);
    sun.position.set(4, -3, 8);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const sc = sun.shadow.camera;
    sc.left = sc.bottom = -6;
    sc.right = sc.top = 6;
    sc.near = 0.5;
    sc.far = 30;
    sun.shadow.bias = -0.0005;
    scene.add(sun, sun.target);
    VW.sun = sun;
    groups.world = new THREE.Group();
    groups.objects = new THREE.Group();
    groups.labels = new THREE.Group();
    scene.add(groups.world, groups.objects, groups.labels);
    raycaster = new THREE.Raycaster();
    buildRobot();
    loadCad();
    buildOverlays();
    FD.on('world', buildWorld);
    FD.on('objects', () => {});
    FD.on('theme', () => {});
    window.addEventListener('resize', VW.resize);
    new ResizeObserver(() => VW.resize()).observe(el);
    setupPicking();
    setupRouteHandles();
    VW.applyShow();
    VW.resize();
  };
  VW.resize = function () {
    if (!renderer) return;
    const w = el.clientWidth,
      h = el.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  VW.applyShow = function (persist) {
    if (persist !== false) FD.store.set('show', VW.show); // Demo: nur anzeigen, gespeicherte Wahl bleibt
    for (const side of C.arms) {
      const A = robot.arms[side];
      A.tcp.visible = VW.show.tcp;
      A.axes.forEach((a, i) => (a.visible = VW.show.frames && (i === 0 || i === 9 || VW.show.frames === true)));
      A.ws.visible = VW.show.workspace;
    }
    robot.baseAxes.visible = VW.show.frames;
    groups.labels.visible = VW.show.labels;
    ov.lidarPts.visible = VW.show.lidar;
    ov.rays.visible = VW.show.rays;
    ov.particles.visible = VW.show.particles;
    ov.trace.visible = ov.traceL.visible = ov.traceR.visible = VW.show.trace;
    ov.path.visible = ov.rawPath.visible = ov.look.visible = VW.show.path;
    ov.search.visible = VW.show.search;
    applyCad();
  };
  VW.clearTrace = function () {
    FD.sim.trace = [];
    FD.sim.traceTcp = { L: [], R: [] };
  };

  /** Ansicht setzen; Kameras auf dem Roboter folgen in sync() */
  // opts.follow = [x, y, z]: Kameraversatz der Ansicht „Folgen“ im Roboter-KS (Standard: schräg von hinten links)
  VW.setView = function (name, opts) {
    VW.viewName = name;
    const b = FD.sim.base;
    const c = Math.cos(b.th),
      s = Math.sin(b.th);
    const tgt = new THREE.Vector3(b.x + c * 0.3, b.y + s * 0.3, 0.8);
    const at = (dx, dy, dz) => camera.position.set(tgt.x + c * dx - s * dy, tgt.y + s * dx + c * dy, tgt.z + dz);
    controls.enabled = true;
    if (name === 'iso') at(2.6, 2.3, 1.7);
    else if (name === 'vorne') at(3.6, 0, 0.5);
    else if (name === 'seite') at(0.2, -3.8, 0.4);
    else if (name === 'gello') {
      // Blick von vorn schräg auf Roboter und GELLO-Pult (links neben dem Roboter)
      const [ox, oy] = VW.GELLO.offset;
      tgt.set(b.x + c * (0.2 + ox / 2) - s * (oy / 2), b.y + s * (0.2 + ox / 2) + c * (oy / 2), 0.85);
      at(3.1, oy / 2 - 1.7, 1.05);
    }
    else if (name === 'oben') {
      tgt.set(b.x, b.y, 0);
      camera.position.set(b.x, b.y - 0.01, 13);
    } else if (name === 'folgen') {
      followOffset = new THREE.Vector3(...((opts && opts.follow) || [-1.9, 1.9, 2.3]));
      followTarget = new THREE.Vector3(0.9, 0, 0.85);
    } else controls.enabled = false;
    if (['iso', 'vorne', 'seite', 'oben', 'gello'].includes(name)) controls.target.copy(tgt);
    FD.emit('view', name);
  };
  /** Kamera frei setzen (Welt-KS, m): Augpunkt und Zielpunkt – z. B. Nahansicht eines Greifers */
  VW.lookAt = function (eye, target) {
    VW.viewName = 'frei';
    controls.enabled = true;
    camera.position.set(eye[0], eye[1], eye[2]);
    controls.target.set(target[0], target[1], target[2]);
    controls.update();
  };

  /** Kamerapose einer Roboterkamera (Welt) */
  function robotCam(name) {
    const S = FD.sim;
    if (name === 'handL' || name === 'handR') {
      const T = S.frames[name === 'handL' ? 'L' : 'R'][8];
      const Tc = M4.mul(T, M4.mul(M4.rotZ(C.gripper.rotZ), M4.trans(-0.072, 0, 0.006))); // Fenster des D405-Gehäuses
      return { T: Tc, fov: 58, look: [0, 0, 1], up: [-1, 0, 0] };
    }
    const Tb = K.baseT(S.base);
    // RealSense D455 am TMR (Montagepunkte aus tmrv0_2.xacro); die Kamera sitzt hinter einem Fenster im Gehäuse –
    // die nahe Schnittebene liegt deshalb 3 cm vor dem Montagepunkt
    const tmrCam = { front: 'front', heck: 'rear', links: 'left', rechts: 'right' }[name];
    if (tmrCam) {
      const cm = C.cams[tmrCam];
      return { T: M4.mul(Tb, M4.mul(M4.trans(cm.x, cm.y, cm.z), M4.rotZ(cm.yaw))), fov: 87, near: 0.03, look: [1, 0, 0], up: [0, 0, 1] };
    }
    // Kopfkamera ZED Mini am Kopf des Montagekits (fr3_duo_head.xacro: head_camera_mounting_point), fährt mit dem Spine
    const hc = C.cams.head;
    return { T: M4.mul(Tb, M4.mul(K.mountT(S.spine.s), M4.mul(M4.trans(hc.x, hc.y, hc.z), M4.rotY(hc.pitch)))), fov: 90, near: 0.02, look: [1, 0, 0], up: [0, 0, 1] };
  }
  function placeCam(cam, name) {
    const rc = robotCam(name);
    const p = M4.pos(rc.T);
    const l = M4.rotVec(rc.T, rc.look),
      u = M4.rotVec(rc.T, rc.up);
    cam.position.set(p[0], p[1], p[2]);
    cam.up.set(u[0], u[1], u[2]);
    cam.lookAt(p[0] + l[0], p[1] + l[1], p[2] + l[2]);
    cam.fov = rc.fov;
    cam.near = rc.near || 0.01;
    cam.updateProjectionMatrix();
  }

  // ------------------------------------------------------------------
  // Auswahl auf dem Boden (Navigationsziel mit Ausrichtung durch Ziehen)
  // ------------------------------------------------------------------
  let pickCb = null,
    pickStart = null;
  VW.pick = function (cb) {
    pickCb = cb;
    el.style.cursor = 'crosshair';
  };
  VW.cancelPick = function () {
    pickCb = null;
    pickStart = null;
    el.style.cursor = '';
  };
  VW.picking = () => !!pickCb;
  function floorPoint(ev) {
    const r = renderer.domElement.getBoundingClientRect();
    const v = new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(v, camera);
    const pl = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    const p = new THREE.Vector3();
    return raycaster.ray.intersectPlane(pl, p) ? p : null;
  }
  /** Welcher Wegpunkt-Griff liegt unter dem Bodenpunkt p? → { i, kind: 'ccw' | 'cw' | 'head' | 'disc' } oder null */
  function routeHit(p) {
    const RT = FD.nav.route;
    if (!p || !RT.pts.length) return null;
    const s = RT.pts[RT.sel];
    if (s) {
      const th = s.th != null ? s.th : 0;
      const at = (r, a) => Math.hypot(p.x - s.x - r * Math.cos(a), p.y - s.y - r * Math.sin(a));
      if (at(RH.btnD, th + Math.PI / 2) < RH.btnR * 1.15) return { i: RT.sel, kind: 'ccw' };
      if (at(RH.btnD, th - Math.PI / 2) < RH.btnR * 1.15) return { i: RT.sel, kind: 'cw' };
      if (at(RH.head0 + 0.06, th) < 0.09) return { i: RT.sel, kind: 'head' };
    }
    let best = null,
      bd = RH.disc;
    RT.pts.forEach((q, i) => {
      const d = Math.hypot(p.x - q.x, p.y - q.y);
      if (d < bd) (bd = d), (best = { i, kind: 'disc' });
    });
    return best;
  }
  /** Wegpunkte drehen: Mausrad über einem Punkt (5°, mit Umschalt 1°), Klick auf ↺/↻ (15°, mit Umschalt 5°),
   *  Ziehen an der Pfeilspitze oder vom Punkt aus (Ausrichtung zeigt zur Maus). Lauscht in der Capture-Phase am
   *  Container, damit OrbitControls (Zoom/Drehen) und das Punktsetzen nicht zusätzlich reagieren. */
  function setupRouteHandles() {
    const N = FD.nav;
    let drag = null;
    const restoreControls = () => (controls.enabled = !VW.ROBOT_CAMS.includes(VW.viewName));
    el.addEventListener(
      'pointerdown',
      (ev) => {
        if (ev.button !== 0 || ev.target !== renderer.domElement) return;
        const hit = routeHit(floorPoint(ev));
        if (!hit) return;
        ev.stopPropagation();
        ev.preventDefault();
        const step = (ev.shiftKey ? 5 : 15) * FD.D2R;
        if (hit.kind === 'ccw' || hit.kind === 'cw') return N.routeRotate(hit.i, hit.kind === 'ccw' ? step : -step);
        if (N.route.sel !== hit.i) N.routeSelect(hit.i);
        drag = { i: hit.i, moved: false };
        controls.enabled = false;
        renderer.domElement.setPointerCapture(ev.pointerId);
      },
      true
    );
    el.addEventListener(
      'pointermove',
      (ev) => {
        const p = floorPoint(ev);
        if (drag) {
          const q = N.route.pts[drag.i];
          if (q && p && Math.hypot(p.x - q.x, p.y - q.y) > 0.15) {
            drag.moved = true;
            N.routeSetTh(drag.i, Math.atan2(p.y - q.y, p.x - q.x), false);
          }
          ev.stopPropagation();
          return;
        }
        if (pickStart || ev.buttons) return;
        const hit = routeHit(p);
        el.style.cursor = hit ? (hit.kind === 'head' ? 'grab' : 'pointer') : pickCb ? 'crosshair' : '';
      },
      true
    );
    const end = (ev) => {
      if (!drag) return;
      ev.stopPropagation();
      if (drag.moved) N.routeChanged();
      drag = null;
      restoreControls();
    };
    el.addEventListener('pointerup', end, true);
    el.addEventListener('pointercancel', end, true);
    el.addEventListener(
      'wheel',
      (ev) => {
        if (ev.target !== renderer.domElement) return;
        const hit = routeHit(floorPoint(ev));
        if (!hit) return;
        ev.stopPropagation();
        ev.preventDefault();
        const d = ev.deltaY || ev.deltaX; // mit Umschalt liefern manche Browser deltaX
        if (!d) return;
        if (N.route.sel !== hit.i) N.routeSelect(hit.i);
        N.routeRotate(hit.i, (d < 0 ? 1 : -1) * (ev.shiftKey ? 1 : 5) * FD.D2R); // Rad nach vorn = gegen den Uhrzeigersinn
      },
      { capture: true, passive: false }
    );
  }
  function setupPicking() {
    const dom = renderer.domElement;
    dom.addEventListener('pointerdown', (ev) => {
      if (!pickCb || ev.button !== 0) return;
      const p = floorPoint(ev);
      if (!p) return;
      pickStart = p;
      controls.enabled = false;
      ov.goal.visible = true;
      ov.goal.position.set(p.x, p.y, 0);
      ev.preventDefault();
    });
    dom.addEventListener('pointermove', (ev) => {
      if (!pickStart) return;
      const p = floorPoint(ev);
      if (p && p.distanceTo(pickStart) > 0.05) ov.goal.rotation.z = Math.atan2(p.y - pickStart.y, p.x - pickStart.x);
    });
    dom.addEventListener('pointerup', (ev) => {
      if (!pickStart) return;
      const p = floorPoint(ev);
      const th = p && p.distanceTo(pickStart) > 0.05 ? Math.atan2(p.y - pickStart.y, p.x - pickStart.x) : FD.sim.base.th;
      const cb = pickCb,
        st = pickStart;
      VW.cancelPick();
      controls.enabled = !VW.ROBOT_CAMS.includes(VW.viewName);
      cb({ x: st.x, y: st.y, th });
    });
  }

  // ------------------------------------------------------------------
  // Synchronisieren und Zeichnen
  // ------------------------------------------------------------------
  let lastScanT = -1;
  VW.sync = function () {
    const S = FD.sim;
    const b = S.base;
    robot.root.position.set(b.x, b.y, 0);
    robot.root.rotation.z = b.th;
    robot.carriage.position.z = C.spine.z0 + C.spine.slideZ + S.spine.s;
    // Lenkantriebe: Lenkwinkel und Raddrehung aus der Ist-Geschwindigkeit
    const now = S.t,
      dtw = Math.max(0, Math.min(0.2, now - (robot.lastWheelT ?? now)));
    robot.lastWheelT = now;
    robot.driveState = K.driveInv(S.vel.vx, S.vel.vy, S.vel.w, robot.driveState);
    robot.driveState.forEach((u, i) => {
      const d = robot.drives[i];
      d.g.rotation.z = u.delta;
      d.angle += u.omega * dtw;
      d.wheel.rotation.y = d.angle;
    });
    for (const side of C.arms) {
      const A = robot.arms[side];
      const F = S.frames[side];
      for (let i = 0; i <= 9; i++) setM(A.frames[i], F[i]);
      const w = S.arm[side].grip;
      for (const f of A.fingers) f.position.y = f.userData.sgn * (w / 2 + 0.012);
      poseRobotiq(A, w);
      const j2 = M4.pos(F[2]);
      A.ws.position.set(j2[0], j2[1], j2[2]);
    }
    // Objekte
    for (const m of groups.objects.children) setM(m, m.userData.obj.T);
    if (groups.objects.children.length !== W.objects.length) buildObjects();
    syncRealEnv();
    // Person
    robot.person.visible = S.person.on && !realEnvOn;
    if (S.person.on) robot.person.position.set(S.person.x, S.person.y, 0);
    if (robot.chargerLed) robot.chargerLed.material.color.set(S.battery.charging ? 0x40c057 : 0x2b8a3e);
    robot.chargerLed && (robot.chargerLed.visible = true);
    // Lidar
    if (realEnvOn) {
      const sc = FD.slam.scan;
      if (VW.show.lidar && sc && sc.t !== lastScanT) {
        lastScanT = sc.t;
        setLine(ov.lidarPts, realScanPoints(b), C.lidar[0].z);
      }
      ov.lidarPts.visible = !!VW.show.lidar;
      ov.rays.visible = false;
    } else if (S.scan.t !== lastScanT && (VW.show.lidar || VW.show.rays)) {
      lastScanT = S.scan.t;
      const pts = S.scanPoints();
      setLine(ov.lidarPts, pts, C.lidar[0].z);
      if (VW.show.rays) {
        const c = Math.cos(b.th),
          s = Math.sin(b.th);
        const segs = [];
        S.scan.beams.forEach((bm, k) => {
          if (k % 3) return;
          const ox = b.x + c * bm.lx - s * bm.ly,
            oy = b.y + s * bm.lx + c * bm.ly;
          const r = Math.min(bm.r, 8);
          const aw = b.th + bm.a;
          segs.push([ox, oy, 0.19], [ox + Math.cos(aw) * r, oy + Math.sin(aw) * r, 0.19]);
        });
        setLine(ov.rays, segs);
      }
    }
    // Partikel
    const L = FD.loc;
    if (VW.show.particles && L.on && L.p.length) {
      const segs = [];
      const n = Math.min(L.p.length, 1500);
      for (let i = 0; i < n; i++) {
        const p = L.p[i];
        segs.push([p.x, p.y, 0.03], [p.x + Math.cos(p.th) * 0.12, p.y + Math.sin(p.th) * 0.12, 0.03]);
      }
      setLine(ov.particles, segs);
      ov.particles.visible = true;
    } else ov.particles.visible = false;
    // Schätzposen
    const gh = (line, pose, on) => {
      line.visible = on && VW.show.ghosts;
      if (line.visible) {
        line.position.set(pose.x, pose.y, 0);
        line.rotation.z = pose.th;
      }
    };
    gh(ov.ghostAmcl, L.est || b, L.on && !!L.est);
    gh(ov.ghostOdom, S.odom, true);
    // Sicherheitsfelder
    const sf = S.safety;
    // Robotermodi: Felder aus twin_node (sf.ext, Footprint des Roboters), sonst die der Simulation
    const fOn = sf.ext ? sf.ext.on : sf.enabled && !sf.muted;
    const showF = VW.show.fields && fOn && sf.prot != null && Math.hypot(S.vel.vx, S.vel.vy) > 0.02;
    for (const [line, d] of [
      [ov.fieldProt, sf.prot],
      [ov.fieldWarn, sf.warn],
    ]) {
      line.visible = !!showF;
      if (showF) {
        line.position.set(b.x, b.y, 0);
        line.rotation.z = b.th;
        line.scale.set(1 + (2 * d) / C.tmr.L, 1 + (2 * d) / C.tmr.W, 1);
      }
    }
    // Navigation
    const N = FD.nav;
    if (ov.routeDirty) buildRoute();
    if (VW.show.path) {
      if (N.path !== VW._path) {
        VW._path = N.path;
        setLine(ov.path, N.path || [], 0.025);
        setLine(ov.rawPath, N.rawPath || [], 0.02);
      }
      ov.look.visible = N.active() && !!N.look;
      if (N.look) ov.look.position.set(N.look[0], N.look[1], 0.04);
    }
    if (VW.show.search && N.expanded !== VW._exp) {
      VW._exp = N.expanded;
      const g = W.grid;
      setLine(ov.search, (N.expanded || []).map((id) => W.cellCenter(id % g.nx, (id / g.nx) | 0)), 0.015);
    }
    if (N.goal && (N.active() || N.state === 'planned' || N.state === 'done')) {
      ov.goal.visible = true;
      ov.goal.position.set(N.goal.x, N.goal.y, 0);
      ov.goal.rotation.z = N.goal.th || 0;
    } else if (!pickStart) ov.goal.visible = false;
    // Spuren
    if (VW.show.trace) {
      setLine(ov.trace, S.trace, 0.008);
      setLine(ov.traceL, S.traceTcp.L);
      setLine(ov.traceR, S.traceTcp.R);
    }
    updateMap();
    syncGhosts();
    syncGello();
    // Folgekamera
    if (VW.viewName === 'folgen' && followOffset && !followDrag) {
      const c = Math.cos(b.th),
        s = Math.sin(b.th);
      const w = (v) => new THREE.Vector3(b.x + c * v.x - s * v.y, b.y + s * v.x + c * v.y, v.z);
      camera.position.lerp(w(followOffset), 0.08);
      controls.target.lerp(w(followTarget), 0.15);
    }
    // Schatten folgt dem Roboter
    VW.sun.position.set(b.x + 4, b.y - 3, 8);
    VW.sun.target.position.set(b.x, b.y, 0);
  };

  // Kamerabilder der Roboterkameras in eigene Zeichenflächen (Reiter „SLAM & Karte“): VW.camOut = [{ name, canvas }],
  // name wie in VIEWS (front, heck, links, rechts, kopf …). Gerendert wird mit demselben Renderer in die linke untere
  // Ecke, das Bild in die Zielfläche kopiert und danach die Hauptansicht darübergezeichnet.
  VW.camOut = null;
  VW.camHz = 8;
  VW.skipMain = false; // Hauptansicht verdeckt (2D-Karte im Vollbild) – nur Kamerabilder rendern
  let camT = 0;
  function renderCams(w, h, helpers) {
    const pr = renderer.getPixelRatio(),
      dom = renderer.domElement;
    const vis = helpers.map((o) => o && o.visible);
    helpers.forEach((o) => o && (o.visible = false));
    for (const side of C.arms) robot.arms[side].tcp.visible = false;
    renderer.setScissorTest(true);
    for (const t of VW.camOut) {
      const cv = t.canvas;
      if (!cv || !cv.width || !cv.height) continue;
      const tw = Math.max(16, Math.min(w, Math.round(cv.width / pr))),
        th = Math.max(12, Math.min(h, Math.round(cv.height / pr)));
      placeCam(pipCam, t.name);
      pipCam.aspect = tw / th;
      pipCam.updateProjectionMatrix();
      renderer.setScissor(0, 0, tw, th);
      renderer.setViewport(0, 0, tw, th);
      renderer.setClearColor(camBg(), 1);
      renderer.clear();
      renderer.render(scene, pipCam);
      cv.getContext('2d').drawImage(dom, 0, dom.height - th * pr, tw * pr, th * pr, 0, 0, cv.width, cv.height);
    }
    renderer.setScissorTest(false);
    helpers.forEach((o, i) => o && (o.visible = vis[i]));
    for (const side of C.arms) robot.arms[side].tcp.visible = VW.show.tcp;
  }

  VW.render = function () {
    if (!renderer) return;
    const w = el.clientWidth,
      h = el.clientHeight;
    const robotView = VW.ROBOT_CAMS.includes(VW.viewName);
    if (robotView) placeCam(camera, VW.viewName);
    else {
      controls.update();
      if (camera.fov !== 45) {
        camera.fov = 45;
        camera.near = 0.02;
        camera.updateProjectionMatrix();
      }
    }
    // in Kamerabildern keine Hilfsgrafik
    const helpers = [ov.target, ov.tc, ov.goal, ov.route, groups.labels];
    const now = performance.now();
    if (VW.camOut && VW.camOut.length && w > 16 && h > 12 && now - camT > 1000 / VW.camHz) {
      camT = now;
      renderCams(w, h, helpers);
    }
    renderer.setViewport(0, 0, w, h);
    renderer.setScissorTest(false);
    renderer.setClearColor(0x000000, 0);
    renderer.clear();
    VW.pipRect = null;
    if (VW.skipMain) return FD.emit('rendered');
    renderer.render(scene, camera);
    if (VW.pip && VW.pip !== VW.viewName) {
      const pw = Math.round(Math.min(w * 0.3, 380)),
        ph = Math.round(pw * 0.75);
      const x = w - pw - 12,
        y = 12;
      placeCam(pipCam, VW.pip);
      pipCam.aspect = pw / ph;
      pipCam.updateProjectionMatrix();
      const vis = helpers.map((o) => o && o.visible);
      helpers.forEach((o) => o && (o.visible = false));
      for (const side of C.arms) robot.arms[side].tcp.visible = false;
      renderer.setScissorTest(true);
      renderer.setScissor(x, y, pw, ph);
      renderer.setViewport(x, y, pw, ph);
      renderer.setClearColor(camBg(), 1);
      renderer.clear();
      renderer.render(scene, pipCam);
      renderer.setScissorTest(false);
      helpers.forEach((o, i) => o && (o.visible = vis[i]));
      for (const side of C.arms) robot.arms[side].tcp.visible = VW.show.tcp;
      VW.pipRect = { x, y: h - y - ph, w: pw, h: ph };
    }
    FD.emit('rendered');
  };
  VW.canvas = () => renderer && renderer.domElement;
})();

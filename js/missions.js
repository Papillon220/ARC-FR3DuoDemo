/* MobileFR3DuoSim – Missionen der mobilen Manipulation (aus Schritten der Ablaufsteuerung zusammengesetzt) */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const M4 = FD.M4,
    W = FD.world;
  const P = FD.poses,
    G = FD.grasp;
  const MS = (FD.missions = {});
  const sim = () => FD.sim;

  /** Radius der Grundfläche eines Objekts (Umkreis) */
  const footR = (o) => Math.hypot(o.size[0], o.size[1]) / 2;
  /** Ablagepunkt auf einer Fläche für das Objekt item: frei, nahe der dem Roboter zugewandten Kante */
  MS.placeTarget = (surfName, item) => MS.placeTargets(surfName, item)[0] || null;
  /** alle freien Ablagepunkte, günstigste zuerst */
  MS.placeTargets = function (surfName, item) {
    const sf = W.surfaces.find((s) => s.name === surfName);
    if (!sf) return [];
    const S = sim();
    const out = [];
    const c = Math.cos(sf.rot),
      s = Math.sin(sf.rot);
    // Grundfläche des Objekts im Kanten-KS (halb, entlang/normal zur Kante): zweiarmige Objekte liegen mit der Griffachse entlang der Kante
    const two = item && S.twoArm(item);
    const ha = two ? item.size[0] / 2 : 0,
      hn = two ? item.size[1] / 2 : 0;
    for (const [nx, ny, half, halfAlong] of [
      [1, 0, sf.w / 2, sf.d / 2],
      [-1, 0, sf.w / 2, sf.d / 2],
      [0, 1, sf.d / 2, sf.w / 2],
      [0, -1, sf.d / 2, sf.w / 2],
    ]) {
      const wx = c * nx - s * ny,
        wy = s * nx + c * ny;
      const inset = Math.max(Math.min(0.22, half * 0.6), hn + 0.02);
      if (inset > 2 * half - hn) continue;
      for (const lat of [0, 0.15, -0.15, 0.25, -0.25, 0.35, -0.35, 0.5, -0.5]) {
        // entlang der Kante verschieben
        const tx = -wy,
          ty = wx;
        const p = [sf.x + wx * (half - inset) + tx * lat, sf.y + wy * (half - inset) + ty * lat, sf.z];
        if (two ? Math.abs(lat) + ha > halfAlong - 0.01 : !W.inBox(sf, p[0], p[1], -0.05)) continue;
        const blocked = W.objects.some((o) => {
          if (o.held || Math.abs(o.T[11] - sf.z) > 0.3) return false;
          const dx = o.T[3] - p[0],
            dy = o.T[7] - p[1];
          const du = Math.max(Math.abs(dx * tx + dy * ty) - ha, 0),
            dn = Math.max(Math.abs(dx * wx + dy * wy) - hn, 0);
          return Math.hypot(du, dn) < (two ? footR(o) + 0.01 : Math.max(0.14, footR(o) + 0.05));
        });
        if (blocked) continue;
        // Kante muss anfahrbar sein
        const th = Math.atan2(-wy, -wx);
        const along = inset + C.tmr.L / 2 + 0.06;
        const b = { x: p[0] + wx * along, y: p[1] + wy * along, th };
        if (S.baseCollision(b)) continue;
        out.push({ p, d: Math.hypot(b.x - S.base.x, b.y - S.base.y) + Math.abs(lat) * 0.5 });
      }
    }
    return out.sort((a, b) => a.d - b.d).map((c) => c.p);
  };

  /**
   * Ablageziel: Name einer Fläche (freier Platz nahe der Kante) oder { name, target() → [x, y, z] } mit z = Unterkante
   * des Objekts (z. B. Platz in einer offenen Kiste)
   */
  const destName = (dest) => (typeof dest === 'string' ? dest : dest.name);
  const destPoint = (dest, o) => (typeof dest === 'string' ? MS.placeTarget(dest, o) : dest.target(o));

  /** kleinste Spine-Stellung, bei der der TCP in Transportpose mindestens auf Höhe z liegt (Spine hebt senkrecht) */
  MS.spineAbove = function (side, z) {
    const zc = M4.pos(FD.kin.chain(side, P.get('carry', side), 0, sim().base)[9])[2];
    return FD.clamp(z - zc, 0, C.spine.stroke);
  };
  /** Spine-Untergrenze an einem Arbeitsplatz: der jeweils andere Arm (Transportpose) bleibt 8 cm über der Fläche */
  const spineMin = (side, p) => MS.spineAbove(side === 'L' ? 'R' : 'L', W.supportZ(p[0], p[1], p[2]) + 0.08);
  /** Spine heben (nie senken – der Greifer könnte noch tief stehen), dann Transportpose */
  const retreatCarry = (ctx) => [
    { t: 'spine', label: 'Spine auf Nennhöhe (Greifer fährt senkrecht hoch)', make: () => ({ s: Math.max(sim().spine.s, C.spine.nominal) }) },
    { t: 'ptp', label: 'Transportpose', make: () => ({ side: ctx.side, q: 'carry', speed: 0.5 }) },
  ];

  /**
   * Arm in eine Vorpose fahren, die für die Spine-Stellung sNew berechnet ist, und erst danach den Spine verstellen:
   * Senkt der Spine ab, steht der Greifer während der Armbewegung höher als die Vorpose und fährt danach senkrecht
   * hinunter – der getragene Würfel streift so weder Tischplatte noch Kistenrand. Hebt der Spine, zuerst heben.
   */
  /** Symmetriewinkel um die senkrechte Greiferachse: Würfel, Becher, Flasche π/2 (Greifer selbst π) */
  const symOf = (o) => (o && (o.kind === 'cube' || o.kind === 'cyl' || o.kind === 'bottle') ? Math.PI / 2 : Math.PI);
  /** Pose um die Greiferachse gedreht (gewählte gleichwertige Gierlage) */
  const rotT = (T, r) => (r ? M4.mul(T, M4.rotZ(r)) : T);
  function preSteps(ctx, sKey, label, poseFn, err, sym) {
    const S = sim();
    return [
      { t: 'spine', label: 'Spine anheben (falls nötig)', make: () => ({ s: Math.max(ctx[sKey], S.spine.s) }) },
      {
        t: 'ptp',
        label,
        make() {
          const r = G.solvePath(ctx.side, poseFn(), S.base, ctx[sKey], S.spine.s, null, sym);
          if (!r.ok) return { error: err };
          ctx['rot_' + sKey] = r.rot;
          return { side: ctx.side, q: r.q };
        },
      },
      { t: 'spine', label: 'Spine absenken (Greifer fährt senkrecht)', make: () => ({ s: ctx[sKey] }) },
    ];
  }

  /** Objekt holen und auf einer Fläche ablegen (ein Arm) */
  MS.fetch = function (objId, surfName, armSel) {
    const o = W.objects.find((x) => x.id === objId);
    if (!o) return FD.toast('Objekt nicht gefunden', 'err');
    const S = sim();
    if (S.twoArm(o)) {
      if (armSel !== 'auto' && o.mass > S.objPayload) FD.toast(o.name + ' (' + o.mass.toFixed(1) + ' kg) übersteigt die Nutzlast eines Arms (' + S.objPayload.toFixed(1) + ' kg) – zweiarmig', 'warn');
      return MS.tray(objId, surfName);
    }
    FD.task.run('Holen & Ablegen: ' + o.name + ' → ' + surfName, MS.fetchSteps(o, surfName, armSel));
  };
  /** Schrittkette „Objekt holen und ablegen“ (ein Arm); dest: Flächenname oder Ziel mit target() */
  MS.fetchSteps = function (o, dest, armSel) {
    const S = sim();
    const ctx = {};
    const surfName = destName(dest);
    const steps = [
      { t: 'grip', side: 'LR', w: C.gripper.stroke, label: 'Greifer öffnen' },
      { t: 'ptp', side: 'LR', q: 'carry', label: 'Arme in Transportpose', speed: 0.5 },
      { t: 'spine', s: C.spine.nominal, label: 'Spine auf Nennhöhe' },
      {
        t: 'nav',
        label: 'Basisplatzierung planen, zum Objekt fahren',
        make() {
          const pb = G.placeBase(M4.pos(o.T), armSel === 'auto' ? null : armSel, { obj: o });
          if (!pb) return { error: 'Keine erreichbare Basispose für „' + o.name + '“ gefunden' };
          ctx.side = pb.side;
          ctx.s = Math.max(pb.s, spineMin(pb.side, M4.pos(o.T)));
          FD.emit('basePlacement', pb);
          return { goal: Object.assign({ name: o.name }, pb.base) };
        },
      },
      ...preSteps(ctx, 's', 'Vorgreifpose (12 cm über dem Objekt)', () => G.pose(o, ctx.side, S.base, 0.12), 'Vorgreifpose nicht erreichbar', symOf(o)),
      { t: 'lin', label: 'Linear absenken (LIN)', make: () => ({ side: ctx.side, T: rotT(G.pose(o, ctx.side, S.base, 0), ctx.rot_s), v: 0.06 }) },
      { t: 'grip', label: 'Greifer schließen', make: () => ({ side: ctx.side, w: 0, expect: true }) },
      { t: 'lin', label: 'Anheben', make: () => ({ side: ctx.side, T: M4.mul(M4.trans(0, 0, 0.15), S.tcp(ctx.side)), v: 0.08 }) },
      ...retreatCarry(ctx),
      { t: 'spine', s: C.spine.nominal, label: 'Spine auf Nennhöhe' },
      {
        t: 'nav',
        label: 'Zur Ablage „' + surfName + '“ fahren',
        make() {
          const p = destPoint(dest, o);
          if (!p) return { error: 'Kein freier Ablageplatz auf „' + surfName + '“' };
          ctx.place = p;
          const pb = G.placeBase([p[0], p[1], p[2] + o.size[2] / 2], ctx.side);
          if (!pb) return { error: 'Ablageplatz nicht erreichbar' };
          ctx.s2 = Math.max(pb.s, spineMin(ctx.side, p));
          return { goal: Object.assign({ name: surfName }, pb.base) };
        },
      },
      ...preSteps(ctx, 's2', 'Vorablagepose', () => G.placePose(o, ctx.side, S.base, ctx.place, 0.1), 'Vorablagepose nicht erreichbar', symOf(o)),
      // senkrecht um die Höhe der Vorablagepose absenken (die Ablagepose hängt von der Gierlage des gehaltenen Objekts ab,
      // das sich beim Schwenk mitgedreht hat – neu berechnet käme die gewählte Drehung doppelt)
      { t: 'lin', label: 'Ablegen (LIN)', make: () => ({ side: ctx.side, T: M4.mul(M4.trans(0, 0, -0.1), S.tcp(ctx.side)), v: 0.05 }) },
      { t: 'grip', label: 'Greifer öffnen', make: () => ({ side: ctx.side, w: C.gripper.stroke }) },
      { t: 'lin', label: 'Zurückziehen', make: () => ({ side: ctx.side, T: M4.mul(M4.trans(0, 0, 0.12), S.tcp(ctx.side)), v: 0.08 }) },
      ...retreatCarry(ctx),
    ];
    return steps;
  };

  /**
   * Objekt mit zwei Griffen (Tablett, Kiste) mit beiden Armen greifen und umsetzen (geschlossene kinematische Kette).
   * Jeder Arm trägt die halbe Last – die 4-kg-Kiste ist nur so zu heben (Nutzlast je FR3: 3 kg inkl. Greifer 0,925 kg).
   */
  MS.tray = function (objId, surfName) {
    const o = W.objects.find((x) => x.id === objId);
    FD.task.run('Zweiarmig: ' + o.name + ' → ' + surfName, MS.traySteps(o, surfName));
  };
  /**
   * Schrittkette „zweiarmig umsetzen“; dest: Flächenname (freier Platz) oder Stellplatz { name, p, yaw, th }
   * (z. B. markierter Regalplatz – Roboter steht frontal davor, Objektmitte genau über p)
   */
  MS.traySteps = function (o, dest) {
    const S = sim();
    const ctx = {};
    const surfName = destName(dest);
    const slot = typeof dest === 'string' ? null : dest;
    const both = (fn) => ({ L: fn('L'), R: fn('R') });
    // geradlinig rückwärts von der Tischkante weg – dort kann die Basis nicht auf der Stelle drehen
    const backOff = (label) => ({
      t: 'nav',
      label,
      make: () => ({ goal: { name: 'zurück', x: S.base.x - 0.3 * Math.cos(S.base.th), y: S.base.y - 0.3 * Math.sin(S.base.th), th: S.base.th } }),
    });
    const steps = [
      { t: 'grip', side: 'LR', w: C.gripper.stroke, label: 'Greifer öffnen' },
      MS.safeCarry('L'),
      MS.safeCarry('R'),
      {
        t: 'nav',
        label: 'Mittig vor ' + o.name + ' fahren',
        make() {
          const pb = G.placeBase(M4.pos(o.T), 'LR', { obj: o });
          if (!pb) return { error: 'Keine Basispose, aus der beide Griffe erreichbar sind' };
          ctx.s = pb.s;
          return { goal: Object.assign({ name: o.name }, pb.base) };
        },
      },
      { t: 'spine', label: 'Spine-Höhe anpassen', make: () => ({ s: ctx.s }) },
      {
        t: 'ptp',
        side: 'LR',
        label: 'Beide Arme über die Griffe',
        make() {
          // je Arm die gleichwertige Gierlage (Griff π-symmetrisch) mit dem kürzesten Gelenkweg
          const q = both((sd) => G.solvePath(sd, G.pose(o, sd, S.base, 0.1), S.base, S.spine.s, S.spine.s, [G.pose(o, sd, S.base, 0)], Math.PI));
          if (!q.L.ok || !q.R.ok) return { error: 'Griffe nicht erreichbar' };
          ctx.rotH = { L: q.L.rot, R: q.R.rot };
          return { q: { L: q.L.q, R: q.R.q } };
        },
      },
      { t: 'lin', side: 'LR', label: 'Synchron absenken', make: () => ({ T: both((sd) => rotT(G.pose(o, sd, S.base, 0), ctx.rotH[sd])), v: 0.05 }) },
      { t: 'grip', side: 'LR', w: 0, expect: true, label: 'Beide Greifer schließen' },
      { t: 'lin', side: 'LR', label: 'Synchron anheben (gleiche Verschiebung)', make: () => ({ T: both((sd) => M4.mul(M4.trans(0, 0, 0.12), S.tcp(sd))), v: 0.05 }) },
      backOff('Mit ' + o.name + ' von der Kante zurücksetzen'),
      {
        t: 'nav',
        label: 'Zur Ablage „' + surfName + '“ fahren',
        make() {
          // Objektmitte im TMR-KS (nach dem Anheben) – an der Ablage soll sie relativ zum Roboter gleich liegen
          const rel = M4.apply(M4.inv(FD.kin.baseT(S.base)), M4.pos(o.T));
          if (slot) {
            // markierter Stellplatz: frontal davor, seitlicher Versatz der Objektmitte ausgeglichen
            const th = slot.th,
              p = slot.p;
            const b = { x: p[0] - Math.cos(th) * rel[0] + Math.sin(th) * rel[1], y: p[1] - Math.sin(th) * rel[0] - Math.cos(th) * rel[1], th };
            const hit = S.baseCollision(b);
            if (hit) return { error: 'Stellplatz „' + slot.name + '“: Basispose kollidiert mit „' + hit + '“' };
            ctx.place = p;
            return { goal: Object.assign({ name: slot.name }, b) };
          }
          const ps = MS.placeTargets(surfName, o);
          if (!ps.length) return { error: 'Kein Ablageplatz auf „' + surfName + '“' };
          let best = null;
          for (const p of ps) {
            const sf = W.surfaceAt(p[0], p[1], p[2]);
            for (let e = 0; e < 4; e++) {
              const a = sf.rot + (e * Math.PI) / 2;
              const half = e % 2 ? sf.d / 2 : sf.w / 2;
              const nx = Math.cos(a),
                ny = Math.sin(a);
              const dEdge = half - ((p[0] - sf.x) * nx + (p[1] - sf.y) * ny);
              if (dEdge > 0.5) continue;
              const th = Math.atan2(-ny, -nx);
              const b = { x: p[0] - Math.cos(th) * rel[0] + Math.sin(th) * rel[1], y: p[1] - Math.sin(th) * rel[0] - Math.cos(th) * rel[1], th };
              if (rel[0] - C.tmr.L / 2 < dEdge + 0.02) continue; // Roboterfront muss vor der Kante bleiben
              if (S.baseCollision(b) || !G.turnFree(b)) continue;
              const d = Math.hypot(b.x - S.base.x, b.y - S.base.y);
              if (!best || d < best.d) best = { b, d, p };
            }
            if (best) break; // günstigster Ablagepunkt mit gültiger Basispose
          }
          if (!best) return { error: 'Keine Basispose für die Ablage' };
          ctx.place = best.p;
          return { goal: Object.assign({ name: surfName }, best.b) };
        },
      },
      {
        t: 'spine',
        label: 'Höhenunterschied mit dem Spine ausgleichen',
        make() {
          // der Spine hebt/senkt beide Schultern gemeinsam – die geschlossene Kette bleibt unverändert
          const dz = ctx.place[2] + o.size[2] / 2 + 0.05 - M4.pos(o.T)[2];
          return { s: FD.clamp(S.spine.s + dz, 0, C.spine.stroke) };
        },
      },
      {
        t: 'lin',
        side: 'LR',
        label: o.name + ' über die Ablage führen',
        make() {
          // gemeinsame Verschiebung für beide Greifer: Objektmitte 5 cm über den Ablagepunkt
          const pc = M4.pos(o.T);
          const d = [ctx.place[0] - pc[0], ctx.place[1] - pc[1], ctx.place[2] + o.size[2] / 2 + 0.05 - pc[2]];
          return { T: both((sd) => M4.mul(M4.trans(d[0], d[1], d[2]), S.tcp(sd))), v: 0.05 };
        },
      },
      { t: 'lin', side: 'LR', label: 'Synchron absenken', make: () => ({ T: both((sd) => M4.mul(M4.trans(0, 0, -0.046), S.tcp(sd))), v: 0.03 }) },
      { t: 'grip', side: 'LR', w: C.gripper.stroke, label: 'Beide Greifer öffnen' },
      {
        t: 'spine',
        label: 'Zurückziehen mit dem Spine (Armstellung bleibt)',
        make() {
          ctx.s3 = S.spine.s;
          return { s: Math.min(S.spine.s + 0.1, C.spine.stroke) };
        },
      },
      { t: 'lin', side: 'LR', label: 'Zurückziehen (Rest)', make: () => ({ T: both((sd) => M4.mul(M4.trans(0, 0, 0.1 - (S.spine.s - ctx.s3)), S.tcp(sd))), v: 0.06 }) },
      // erst geradlinig zurücksetzen, dann umorientieren – im Regal würde der PTP-Schwenk Böden oder Seitenwände streifen
      backOff('Von der Ablage zurücksetzen'),
      MS.safeCarry('L'),
      MS.safeCarry('R'),
    ];
    return steps;
  };

  // ------------------------------------------------------------------
  // Use Case: Würfel nach Farbe in zwei Kisten sortieren, Kisten in die markierten Regalplätze stellen
  // ------------------------------------------------------------------
  /**
   * Plätze im Kisten-KS (x entlang der Griffachse): vier in der Mittelreihe, dann vier versetzt (für bis zu 8 Würfel) –
   * so passen die geöffneten Finger (±79 mm) überall zwischen Würfel und Kistenwand
   */
  const BOX_SPOTS = [
    [-0.12, 0],
    [0.12, 0],
    [-0.04, 0],
    [0.04, 0],
    [-0.08, 0.09],
    [0.08, -0.09],
    [0.08, 0.09],
    [-0.08, -0.09],
  ];
  /**
   * Ziel „in die Kiste“: freie Plätze auf dem Kistenboden (kein anderer Würfel näher als 4 cm), Würfel wird 2 cm unter
   * dem Rand losgelassen; targets() liefert alle freien Plätze, target() den ersten
   */
  MS.intoBox = (bx) => {
    const targets = (o) => {
      const inside = W.objects.filter((c) => c !== o && c.inBox && c.inBox.box === bx);
      const out = [];
      for (const sp of BOX_SPOTS) {
        const p = M4.apply(bx.T, [sp[0], sp[1], 0]);
        if (inside.some((c) => Math.hypot(c.T[3] - p[0], c.T[7] - p[1]) < 0.04)) continue;
        out.push([p[0], p[1], bx.T[11] + bx.size[2] / 2 - 0.02]);
      }
      return out;
    };
    return { name: bx.name, targets, target: (o) => targets(o)[0] || null };
  };
  /**
   * Einen Würfel ohne Basisbewegung in die Kiste legen: Arm auf der Seite der Kiste (im TMR-KS links → linker Arm),
   * Spine bleibt auf Nennhöhe. Vorposen über IK mit kollisionsfreiem PTP-Weg, Absenken/Anheben linear.
   */
  MS.sortCubeSteps = function (o, bx, opt) {
    const S = sim();
    const ctx = {};
    opt = opt || { first: true, last: true };
    /** Arm auf der Seite der Kiste (im TMR-KS links → linker Arm) */
    const pickSide = () => {
      const rel = M4.apply(M4.inv(FD.kin.baseT(S.base)), M4.pos(bx.T));
      ctx.side = rel[1] >= 0 ? 'L' : 'R';
    };
    /** Hubhöhe nach dem Greifen: Würfelunterkante 5 cm über den Kistenrand (mindestens 15 cm) */
    const liftH = () => Math.max(0.15, bx.T[11] + bx.size[2] / 2 + 0.05 - (o.T[11] - o.size[2] / 2));
    const pre = (label, poseFn, err, followFn) => ({
      t: 'ptp',
      label,
      make() {
        const r = ctx.preR || G.solvePath(ctx.side, poseFn(), S.base, S.spine.s, S.spine.s, followFn && followFn(), Math.PI / 2);
        ctx.preR = null;
        ctx.rotG = r.rot;
        return r.ok && !r.pathWarn ? { side: ctx.side, q: r.q, speed: 0.5 } : { error: err };
      },
    });
    const graspPose = () => G.pose(o, ctx.side, S.base, liftH());
    const graspFollow = () => [G.pose(o, ctx.side, S.base, 0), G.pose(o, ctx.side, S.base, liftH())];
    const steps = [];
    if (opt.first)
      steps.push({
        t: 'ptp',
        label: 'Anderen Arm außen parken',
        make() {
          pickSide();
          const other = ctx.side === 'L' ? 'R' : 'L';
          const r = MS.parkQ(other);
          return r ? { side: other, q: r, speed: 0.5 } : { t: 'wait', dur: 0 }; // sonst bleibt er über seiner Kiste stehen
        },
      });
    steps.push(
      {
        t: 'grip',
        label: 'Greifer öffnen',
        make() {
          pickSide();
          return { side: ctx.side, w: C.gripper.stroke };
        },
      },
      {
        // ohne Parken direkt vom Kistenrand zum nächsten Würfel; nur wenn dafür kein geprüfter Weg existiert, über die Parkpose
        t: 'ptp',
        label: 'Zwischenpose (nur falls nötig)',
        make() {
          const r = G.solvePath(ctx.side, graspPose(), S.base, S.spine.s, S.spine.s, graspFollow(), Math.PI / 2);
          if (r.ok && !r.pathWarn) {
            ctx.preR = r; // im nächsten Schritt verwenden
            return { t: 'wait', dur: 0 };
          }
          const q = MS.parkQ(ctx.side);
          return q ? { side: ctx.side, q, speed: 0.5 } : { t: 'wait', dur: 0 };
        },
      },
      // Vorgreifpose auf Höhe des Kistenrands (+5 cm): der Schwenk dorthin führt über die Kistenwand, nicht hindurch
      pre('Vorgreifpose (über Kistenrandhöhe)', graspPose, 'Vorgreifpose für „' + o.name + '“ nicht erreichbar', graspFollow),
      { t: 'lin', label: 'Linear absenken (LIN)', make: () => ({ side: ctx.side, T: rotT(G.pose(o, ctx.side, S.base, 0), ctx.rotG), v: 0.06 }) },
      { t: 'grip', label: 'Greifer schließen', make: () => ({ side: ctx.side, w: 0, expect: true }) },
      {
        t: 'lin',
        label: 'Senkrecht über den Kistenrand anheben',
        make() {
          // Würfelunterkante 5 cm über den Rand – erst dann schwenken, sonst streift der Würfel die Kistenwand
          return { side: ctx.side, T: M4.mul(M4.trans(0, 0, liftH()), S.tcp(ctx.side)), v: 0.1 };
        },
      },
      {
        t: 'ptp',
        label: 'Über ' + bx.name + ' schwenken',
        make() {
          // ersten freien Platz wählen, für den Anfahrt, Absenken und Rückzug kollisionsfrei sind
          for (const p of MS.intoBox(bx).targets(o)) {
            const T = (z) => G.placePose(o, ctx.side, S.base, p, z);
            // mit voll geöffneten Fingern prüfen: am Ablagepunkt wird losgelassen, der Rückzug erfolgt geöffnet
            S.planFingerW = C.gripper.stroke;
            let r;
            try {
              r = G.solvePath(ctx.side, T(0.1), S.base, S.spine.s, S.spine.s, [T(0), T(0.12)], Math.PI / 2);
            } finally {
              S.planFingerW = null;
            }
            if (r.ok && !r.pathWarn) {
              ctx.place = p;
              ctx.rotP = r.rot;
              return { side: ctx.side, q: r.q, speed: 0.5 };
            }
          }
          return { error: 'Kein erreichbarer freier Platz in ' + bx.name };
        },
      },
      { t: 'lin', label: 'In die Kiste absenken (LIN)', make: () => ({ side: ctx.side, T: M4.mul(M4.trans(0, 0, -0.1), S.tcp(ctx.side)), v: 0.05 }) }, // senkrecht, wie geprüft
      { t: 'grip', label: 'Greifer öffnen', make: () => ({ side: ctx.side, w: C.gripper.stroke }) },
      { t: 'lin', label: 'Zurückziehen', make: () => ({ side: ctx.side, T: M4.mul(M4.trans(0, 0, 0.12), S.tcp(ctx.side)), v: 0.08 }) },
    );
    // geparkt wird erst nach dem letzten Würfel dieses Arms – dazwischen direkt vom Kistenrand zum nächsten Würfel
    if (opt.last)
      steps.push({
        t: 'ptp',
        label: 'Arm außen parken',
        make() {
          const r = MS.parkQ(ctx.side);
          return r ? { side: ctx.side, q: r, speed: 0.5 } : { t: 'wait', dur: 0 }; // Rückzugspunkt über der Kiste ist Warteposition
        },
      });
    return steps;
  };
  /**
   * Parkpose beim Sortieren: TCP außen neben dem Tisch (0,6 m vor der Basismitte, 0,42 m seitlich, 1,12 m hoch),
   * damit der andere Arm auch Würfel auf der Gegenseite kollisionsfrei erreicht → Gelenkwinkel oder null
   */
  MS.parkQ = function (side) {
    const S = sim();
    const Tb = FD.kin.baseT(S.base);
    const p = M4.apply(Tb, [0.6, side === 'L' ? 0.42 : -0.42, 1.12]);
    const r = G.solvePath(side, P.down(p, S.base.th), S.base, S.spine.s, S.spine.s, null, Math.PI);
    return r.ok && !r.pathWarn ? r.q : null; // nur mit geprüftem Weg
  };

  /**
   * Arm geprüft in die Transportpose: Ziel ist die TCP-Lage der Transportpose, gelöst mit kollisionsfreiem PTP-Weg
   * (Kisten, Würfel, Körper) – ein ungeprüfter Gelenkraum-Weg kann über einer Kiste absinken
   */
  MS.safeCarry = (side) => ({
    t: 'ptp',
    label: (side === 'L' ? 'Linker' : 'Rechter') + ' Arm geprüft in Transportpose',
    make() {
      const S = sim();
      const T = FD.kin.chain(side, P.get('carry', side), S.spine.s, S.base)[9];
      const r = G.solvePath(side, T, S.base, S.spine.s, S.spine.s, null, Math.PI);
      return { side, q: r.ok && !r.pathWarn ? r.q : P.get('carry', side), speed: 0.5 }; // ohne freien Weg: direkt (wie bisher)
    },
  });

  /** Prüft die Sortierkonfiguration → Fehlermeldung oder null */
  MS.sortCheck = function () {
    if (W.scenario !== 'sortieren') return 'Szenario „Sortieren & Einlagern“ laden';
    const sA = W.slotFor('A'),
      sB = W.slotFor('B');
    if (!sA || !sB) return 'Jeder Kiste muss ein Regalplatz zugeordnet sein';
    if (sA === sB) return 'Kiste A und Kiste B brauchen verschiedene Regalplätze';
    return null;
  };
  /** Gesamter Ablauf als eine Schrittkette (Phasen: je Würfel, je Kiste) */
  MS.sort = function () {
    const err = MS.sortCheck();
    if (err) return FD.toast(err, 'err');
    const S = sim();
    const boxes = ['A', 'B'].map((k) => W.objects.find((o) => o.sortKey === k));
    // Würfel, die noch nicht in ihrer Kiste liegen
    const cubes = W.objects.filter((o) => o.tag && !(o.inBox && o.inBox.box === W.sortBoxFor(o)));
    const steps = [];
    const add = (phase, list) => list.forEach((st) => steps.push(Object.assign(st, { phase })));
    const SP = W.sortPose;
    add('Vorbereitung', [
      { t: 'grip', side: 'LR', w: C.gripper.stroke, label: 'Greifer öffnen' },
      { t: 'ptp', side: 'LR', q: 'carry', label: 'Arme in Transportpose', speed: 0.5 },
      { t: 'spine', s: C.spine.nominal, label: 'Spine auf Nennhöhe' },
      {
        t: 'nav',
        label: 'Zum Sortierplatz fahren (falls nötig)',
        make: () =>
          Math.hypot(S.base.x - SP.x, S.base.y - SP.y) < 0.03 && Math.abs(FD.wrapPi(S.base.th - SP.th)) < 0.03
            ? { t: 'wait', dur: 0 }
            : { goal: Object.assign({ name: 'Sortierplatz' }, SP) },
      },
    ]);
    // erst der linke Arm alle Würfel für Kiste A, dann der rechte alle für Kiste B – kein Hin- und Herwechseln, geparkt
    // wird nur beim Wechsel; je Arm zuerst die Würfel nahe seiner Kiste. Die Basis bleibt am Sortierplatz stehen.
    const order = [];
    for (const k of ['A', 'B']) {
      const bx = boxes.find((b) => b.sortKey === k);
      const run = cubes.filter((c) => W.sort.assign[c.tag] === k).sort((a, b) => Math.hypot(a.T[3] - bx.T[3], a.T[7] - bx.T[7]) - Math.hypot(b.T[3] - bx.T[3], b.T[7] - bx.T[7]));
      run.forEach((c, j) => order.push({ c, bx, first: j === 0, last: j === run.length - 1 }));
    }
    order.forEach(({ c, bx, first, last }, i) => {
      add('Würfel ' + (i + 1) + '/' + order.length + ': ' + c.name + ' → ' + bx.name, MS.sortCubeSteps(c, bx, { first, last }));
    });
    for (const bx of boxes) {
      const slot = W.slotFor(bx.sortKey);
      const code = W.sortCode(bx.sortKey).map((c) => c[0]);
      add(bx.name + ' (' + (code.join('/') || 'ohne Kennung') + ') → ' + slot.name, MS.traySteps(bx, slot));
    }
    add('Abschluss', [
      { t: 'ptp', side: 'LR', q: 'carry', label: 'Arme in Transportpose', speed: 0.5 },
      { t: 'nav', label: 'Zurück zum Sortiertisch', goal: Object.assign({ name: 'Start' }, W.places.Start) },
      { t: 'ptp', side: 'LR', q: 'home', label: 'Grundstellung', speed: 0.5 },
    ]);
    S.sortT0 = S.t;
    FD.task.run('Würfel sortieren & einlagern', steps);
  };

  /** Zur Ladestation fahren und andocken */
  MS.charge = function () {
    FD.task.run('Laden', [
      { t: 'ptp', side: 'LR', q: 'carry', label: 'Arme in Transportpose', speed: 0.5 },
      { t: 'spine', s: 0.2, label: 'Spine absenken (Schwerpunkt)' },
      { t: 'dock', label: 'Zur Ladestation fahren und andocken' },
    ]);
  };
})();

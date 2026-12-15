/* MobileFR3DuoSim – Arm-Demo wie auf dem realen TMR (ROS-2-Node arm_demo im Paket tmr_spine_teleop)
 *
 * Bedienung (Controller): RB halten +  A = linker Arm in die Kompaktstellung,  B = rechter Arm in die Kompaktstellung,
 *                                      Steuerkreuz ←/→ = Demo linker/rechter Arm (nur aus der Kompaktstellung),
 *                                      Steuerkreuz ↑/↓ = Spine heben/senken.
 * Wie am realen Roboter laufen alle Fahrten als PTP-Abschnitte (franka_ros2 ptp_motion, hier libfranka-MotionGenerator).
 * Ein begonnener Abschnitt läuft immer zu Ende – ein laufender PTP lässt sich in franka_ros2 2.3.0 nicht abbrechen; wird
 * RB losgelassen, pausiert der Arm am Ende des Abschnitts. Ohne Controller starten die Knöpfe im Reiter
 * „Manuelle Steuerung“ die Fahrten ohne Totmann.
 * Kompaktstellung und Demo-Posen sind offline mit dem Kollisionsmodell aus franka_description geprüft (beide Demos
 * gleichzeitig in beliebiger Phase: Armabstand ≥ 20 cm, Abstand zu Säule/Kopf/Basis ≥ 10 cm). Die Fahrt in die
 * Kompaktstellung wird aus der aktuellen Lage über eine Roadmap geplant (js/armdemo-roadmap.js); jeder Abschnitt
 * wird vor dem Start mit der Kollisionsprüfung der Simulation kontrolliert.
 */
(function () {
  'use strict';
  const FD = window.FD;
  const C = FD.config;
  const S = FD.sim;

  const AD = (FD.armdemo = {});
  // linker Arm; der rechte Arm fährt spiegelbildlich (Montage symmetrisch zur xz-Ebene)
  AD.COMPACT = [0.1438, -1.6861, -2.4481, -0.6868, 1.2784, 1.1399, 0.3979];
  // Demo „Pick & Place am Tisch“ (linker Arm): Würfel von A = (0,92 | 0,30) nach B = (0,78 | 0,48) und zurück,
  // Greifer senkrecht (Gier 0,75 rad), TCP-Höhe 0,775 m (Würfelmitte) bzw. 0,895 m darüber bei Spine 0,6 m und
  // Tischhöhe 0,75 m (Szenario „Teleoperation“). Gelenkwinkel per IK mit nach außen zeigendem Ellenbogen; Absenken
  // als Gerade im Gelenkraum weicht ≤ 6 mm von der Senkrechten ab. Offline geprüft (beide Arme gleichzeitig in
  // beliebiger Phase): Armabstand ≥ 21 cm, zur Mittelebene ≥ 10 cm, Säule/Kopf/Basis ≥ 10 cm, über der Tischplatte
  // ≥ 14 cm außer beim Greifen. Ein- und Ausfahrt aus der Kompaktstellung über zwei Zwischenposen.
  AD.TABLE = { A: [0.92, 0.3], B: [0.78, 0.48], yaw: 0.75, spine: 0.6, top: 0.75 };
  AD.DEMO = [
    { q: [-0.3601, -0.564, -0.6062, -1.7202, 0.8021, 1.4233, -0.7968] }, // Anfahrt 1
    { q: [-0.5384, 0.3179, 1.3105, -1.6378, -0.3579, 2.2986, -2.6297] }, // Anfahrt 2
    { q: [-0.7693, 1.0698, 1.3699, -2.5661, -1.0123, 2.9821, -2.3329] }, // über A
    { q: [-0.1863, 0.9376, 0.9778, -2.3336, -1.0233, 3.3113, -2.1813], grip: 'close' }, // greifen A
    { q: [-0.7693, 1.0698, 1.3699, -2.5661, -1.0123, 2.9821, -2.3329] }, // anheben A
    { q: [-0.9447, 0.3776, 1.9561, -2.6035, -1.7087, 3.4455, -0.9173] }, // über B
    { q: [-0.9291, -0.458, 2.0237, -2.4269, -1.08, 4.0309, -1.0367], grip: 'open' }, // ablegen B
    { q: [-0.9447, 0.3776, 1.9561, -2.6035, -1.7087, 3.4455, -0.9173] }, // anheben B
    { q: [-0.9291, -0.458, 2.0237, -2.4269, -1.08, 4.0309, -1.0367], grip: 'close' }, // greifen B
    { q: [-0.9447, 0.3776, 1.9561, -2.6035, -1.7087, 3.4455, -0.9173] }, // anheben B
    { q: [-0.7693, 1.0698, 1.3699, -2.5661, -1.0123, 2.9821, -2.3329] }, // über A
    { q: [-0.1863, 0.9376, 0.9778, -2.3336, -1.0233, 3.3113, -2.1813], grip: 'open' }, // ablegen A
    { q: [-0.7693, 1.0698, 1.3699, -2.5661, -1.0123, 2.9821, -2.3329] }, // anheben A
    { q: [-0.5384, 0.3179, 1.3105, -1.6378, -0.3579, 2.2986, -2.6297] }, // Rückweg 1
    { q: [-0.3601, -0.564, -0.6062, -1.7202, 0.8021, 1.4233, -0.7968] }, // Rückweg 2
    { q: AD.COMPACT },
  ];
  AD.vHome = 0.3; // rad/s, schnellste Achse (wie am Roboter)
  AD.vDemo = 0.4;
  AD.seg = 0.5; // Kompaktstellung: Abschnitte ≤ 0,5 rad
  AD.tol = 0.05; // Demo nur, wenn jede Achse ≤ 0,05 rad von der Kompaktstellung entfernt
  AD.paused = false; // Pause-Knopf (ohne Controller)

  const mirror = (q) => [-q[0], q[1], -q[2], q[3], -q[4], q[5], -q[6]];
  const pose = (side, q) => (side === 'L' ? q.slice() : mirror(q));
  const dist = (a, b) => Math.max(...a.map((x, i) => Math.abs(x - b[i])));
  const lerp = (a, b, t) => a.map((x, i) => x + (b[i] - x) * t);
  AD.home = (side) => pose(side, AD.COMPACT);
  AD.demo = (side) => AD.DEMO.map((w) => ({ q: pose(side, w.q), grip: w.grip }));

  /** Tisch einrichten: Szenario „Teleoperation“, Spine 0,6 m, Arme kompakt, je ein Würfel bei A (links/rechts) */
  AD.setupTable = function () {
    AD.stop();
    S.loadScenario('teleop');
    const W = FD.world;
    W.objects = W.objects.filter((o) => o.kind === 'cube').slice(0, 2);
    const t = AD.TABLE;
    W.objects.forEach((o, i) => {
      const sg = i === 0 ? 1 : -1;
      o.name = i === 0 ? 'Würfel links' : 'Würfel rechts';
      o.T = FD.M4.mul(FD.M4.trans(t.A[0], sg * t.A[1], t.top + o.size[2] / 2), FD.M4.rotZ(sg * t.yaw));
      o.home = new Float64Array(o.T);
    });
    S.spine.s = S.spine.cmd = t.spine;
    for (const side of C.arms) {
      S.arm[side].q = AD.home(side);
      S.arm[side].qc = AD.home(side);
      S.setGrip(side, C.gripper.stroke);
      S.arm[side].grip = C.gripper.stroke;
    }
    FD.emit('objects');
    FD.toast('Tisch eingerichtet: Spine 0,6 m, Arme in Kompaktstellung, je ein Würfel bei A');
  };

  const mk = () => ({ task: null, queue: [], replanned: false, gen: 0, msg: 'bereit', waitUntil: 0 });
  AD.st = { L: mk(), R: mk() };
  const name = (side) => (side === 'L' ? 'linker Arm' : 'rechter Arm');

  /** Kollisionen einer Stellung des Arms (anderer Arm und Spine wie kommandiert) */
  function collisions(side, q) {
    const st = Object.assign({}, S.cmdState(), side === 'L' ? { qL: q } : { qR: q });
    return S.allCollisions(st).length;
  }
  /** Gerade im Gelenkraum frei? Liegt schon der Start in Kollision (z. B. nach Teach-In), darf es nicht schlimmer werden. */
  AD.pathFree = (side, q0, q1) => pathFree(side, q0, q1);
  function pathFree(side, q0, q1) {
    const c0 = collisions(side, q0);
    const n = Math.max(2, Math.ceil(dist(q0, q1) / 0.05) + 1);
    for (let k = 1; k < n; k++) if (collisions(side, lerp(q0, q1, k / (n - 1))) > c0) return false;
    return true;
  }
  /** Route glätten: jeweils den am weitesten entfernten noch direkt freien Routenpunkt anfahren */
  function shortcut(side, q, route) {
    const out = [];
    let cur = q,
      i = 0;
    while (i < route.length) {
      let nxt = i;
      for (let j = Math.min(route.length - 1, i + 6); j > i; j--)
        if (dist(cur, route[j]) <= 2.0 && pathFree(side, cur, route[j])) {
          nxt = j;
          break;
        }
      out.push(route[nxt]);
      cur = route[nxt];
      i = nxt + 1;
    }
    return out;
  }
  /** Weg in die Kompaktstellung: direkt oder über den nächsten frei erreichbaren Roadmap-Knoten */
  AD.planHome = function (side, q) {
    const h = AD.home(side);
    if (pathFree(side, q, h)) return [h];
    const RM = FD.armdemoRoadmap;
    const nodes = RM.nodes.map((n) => pose(side, n));
    const order = nodes.map((n, i) => [dist(q, n), i]).sort((a, b) => a[0] - b[0]);
    for (const [d, i] of order.slice(0, 12)) {
      if (d > 1.6) break;
      if (!pathFree(side, q, nodes[i])) continue;
      const route = [];
      for (let j = i; j >= 0; j = RM.next[j]) route.push(nodes[j]);
      return shortcut(side, q, route);
    }
    return null;
  };

  /** Auftrag: task = 'home' (Kompaktstellung) | 'demo' */
  AD.request = function (side, task) {
    const a = AD.st[side];
    if (S.estop || S.reflex) {
      FD.toast('Arm-Demo: erst Not-Halt bzw. Reflex quittieren', 'warn');
      return;
    }
    if (a.task === task) return; // läuft schon bzw. wird fortgesetzt
    const q = S.arm[side].qc.slice();
    if (task === 'demo') {
      if (dist(q, AD.home(side)) > AD.tol) {
        a.msg = 'Demo nur aus der Kompaktstellung';
        FD.toast(`Arm-Demo ${name(side)}: nur aus der Kompaktstellung – zuerst RB + ${side === 'L' ? 'A' : 'B'}`, 'warn');
        return;
      }
      a.queue = AD.demo(side);
    } else {
      const route = AD.planHome(side, q);
      if (!route) {
        a.msg = 'kein freier Weg';
        FD.toast(`Arm-Demo ${name(side)}: kein freier Weg in die Kompaktstellung – Arm näher heranführen`, 'err');
        return;
      }
      a.queue = route.map((q) => ({ q }));
      a.replanned = false;
    }
    a.task = task;
    a.gen++; // ein laufender Abschnitt gehört zum alten Auftrag
    a.msg = task === 'home' ? `Kompaktstellung (${a.queue.length - 1} Zwischenposen)` : 'Demo';
  };
  AD.stop = function () {
    for (const side of C.arms) {
      const a = AD.st[side];
      a.task = null;
      a.queue = [];
      a.gen++;
      a.msg = 'gestoppt';
    }
  };
  AD.running = () => C.arms.some((s) => AD.st[s].task);

  /** Freigabe: mit Controller nur bei gehaltenem RB (wie am Roboter), sonst über den Pause-Knopf */
  AD.enabled = () => {
    const P = FD.pad;
    return !AD.paused && (P && P.connected ? P.out.active : true);
  };

  AD.tick = function () {
    if (S.paused) return;
    for (const side of C.arms) {
      const a = AD.st[side];
      if (!a.task) continue;
      if (S.estop || S.reflex) {
        S.stopPlayer(side);
        a.task = null;
        a.queue = [];
        a.msg = S.estop ? 'Not-Halt' : 'Reflex – abgebrochen';
        continue;
      }
      if (S.armBusy(side)) continue; // begonnener Abschnitt läuft zu Ende
      if (S.t < a.waitUntil) continue; // Greifer schließt bzw. öffnet
      if (!a.queue.length) {
        a.msg = a.task === 'home' ? 'Kompaktstellung erreicht' : 'Demo beendet';
        a.task = null;
        continue;
      }
      if (!AD.enabled()) {
        a.msg = 'pausiert (RB halten)';
        continue;
      }
      const q0 = S.arm[side].qc.slice();
      const tgt = a.queue[0].q;
      const m = dist(q0, tgt);
      if (m < 0.003) {
        AD.arrived(side, a);
        continue;
      }
      const last = !(a.task === 'home' && m > AD.seg);
      const q1 = last ? tgt : lerp(q0, tgt, AD.seg / m);
      if (!pathFree(side, q0, q1)) {
        if (a.task === 'home' && !a.replanned) {
          const route = AD.planHome(side, q0);
          a.replanned = true;
          if (route) {
            a.queue = route.map((q) => ({ q }));
            a.msg = 'neu geplant';
            continue;
          }
        }
        a.task = null;
        a.queue = [];
        a.msg = 'Abschnitt verworfen (Kollision)';
        FD.toast(`Arm-Demo ${name(side)}: Abschnitt verworfen – Kollisionsgefahr`, 'err');
        continue;
      }
      const v = a.task === 'home' ? AD.vHome : AD.vDemo;
      const gen = a.gen;
      a.msg = (a.task === 'home' ? 'Kompaktstellung' : 'Demo') + ` – noch ${a.queue.length} Ziel(e)`;
      AD.internal = true; // Abschnitt der Arm-Demo: der Zwilling schickt dem Roboter den Auftrag, nicht die Einzelziele
      S.playPTP(side, q1, v / C.mg.dq[0], () => {
        if (a.gen === gen && last && a.queue.length) AD.arrived(side, a);
      });
      AD.internal = false;
    }
  };
  /** Wegpunkt erreicht: ggf. Greifer betätigen (nur Simulation – der Robotiq ist am realen Roboter noch nicht angebunden) */
  AD.arrived = function (side, a) {
    const w = a.queue.shift();
    if (w && w.grip) {
      S.setGrip(side, w.grip === 'close' ? 0 : C.gripper.stroke);
      a.waitUntil = S.t + 1.2;
    }
  };
  FD.on('frame', () => AD.tick());
})();

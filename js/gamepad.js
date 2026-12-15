/* MobileFR3DuoSim – Steuerung mit Xbox-Controller (Gamepad-API), Belegung wie im Gamepad-Demo des TMR */
(function () {
  'use strict';
  const FD = window.FD;
  const U = FD.ui;

  const P = (FD.pad = { connected: false, id: '', out: { active: false, vx: 0, vy: 0, w: 0, spine: 0, cart: [0, 0, 0], mode: '–' }, prev: [] });
  const DZ = 0.12;
  const dz = (v) => (Math.abs(v) < DZ ? 0 : (v - Math.sign(v) * DZ) / (1 - DZ));

  // Standard-Mapping: 0 A, 1 B, 2 X, 3 Y, 4 LB, 5 RB, 6 LT, 7 RT, 9 Start, 12–15 Steuerkreuz ↑↓←→;
  // Achsen 0/1 linker Stick, 2/3 rechter Stick
  P.tick = function () {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    const gp = [...pads].find((g) => g && g.connected);
    const o = P.out;
    if (!gp) {
      P.connected = false;
      o.active = false;
      return;
    }
    P.connected = true;
    P.id = gp.id.replace(/\(.*?\)/g, '').trim().slice(0, 40);
    const b = (i) => gp.buttons[i] && gp.buttons[i].pressed;
    const val = (i) => (gp.buttons[i] ? gp.buttons[i].value : 0);
    const edge = (i) => b(i) && !P.prev[i];
    const ax = gp.axes.map(dz);
    o.active = b(5); // RB = Freigabe (Totmann)
    const fast = b(4); // LB = höhere Geschwindigkeit
    const k = fast ? 1 : 0.4;
    o.vx = o.vy = o.w = o.spine = 0;
    o.cart = [0, 0, 0];
    if (o.active) {
      if (b(3)) {
        // Y halten: Sticks verfahren den TCP des aktiven Arms
        o.cart = [-ax[1] * k, -ax[0] * k, -ax[3] * k];
        o.mode = 'TCP ' + U.activeArm + ' kartesisch';
      } else {
        o.vx = -ax[1] * k;
        o.vy = -ax[0] * k;
        o.w = -ax[2] * k;
        o.mode = fast ? 'Fahren (schnell)' : 'Fahren';
      }
      // Spine: LT/RT stufenlos, Steuerkreuz ↑/↓ wie im Gamepad-Demo des realen TMR (tmr_spine_teleop)
      o.spine = val(7) - val(6) + (b(12) ? 1 : 0) - (b(13) ? 1 : 0);
    } else o.mode = 'gesperrt';
    const AD = FD.armdemo;
    if (o.active && AD) {
      // wie am realen TMR (twin_node): RB + A/B = Home-Pose links/rechts, RB + X = Cart-Demo,
      // RB + Steuerkreuz ←/→ = Demo links/rechts
      const pa = (act) => (FD.twin && FD.twin.padAction ? FD.twin.padAction(act) : null);
      if (edge(0)) pa('homeL');
      if (edge(1)) pa('homeR');
      if (edge(2)) pa('cart');
      if (edge(14)) AD.request('L', 'demo');
      if (edge(15)) AD.request('R', 'demo');
      if (AD.running()) o.mode += ' · Arm-Demo';
    } else {
      if (edge(0)) FD.sim.toggleGrip(U.activeArm);
      if (edge(1)) U.setActiveArm('R');
    }
    if (edge(2)) U.setActiveArm('L');
    if (edge(9)) {
      if (FD.sim.estop) FD.sim.ackEstop();
      if (FD.sim.reflex) FD.sim.errorRecovery();
    }
    if (edge(8)) FD.sim.triggerEstop('NOT-HALT (Controller)');
    P.prev = gp.buttons.map((x) => x.pressed);
  };
  window.addEventListener('gamepadconnected', (e) => FD.toast('Controller verbunden: ' + e.gamepad.id.slice(0, 40), 'ok'));
  window.addEventListener('gamepaddisconnected', () => FD.toast('Controller getrennt', 'warn'));
})();

/* MobileFR3DuoSim – Start und Hauptschleife */
(function () {
  'use strict';
  const FD = window.FD;

  function fatal(msg) {
    const vp = document.getElementById('viewport');
    vp.appendChild(FD.h('div', { class: 'fatal', html: msg }));
  }

  window.addEventListener('DOMContentLoaded', () => {
    if (!window.THREE || !THREE.OrbitControls) {
      fatal('<div><b>Three.js konnte nicht geladen werden.</b><br>Der Simulator lädt die 3D-Bibliothek aus dem Internet (cdn.jsdelivr.net).<br>Bitte Internetverbindung prüfen und die Seite neu laden.</div>');
      return;
    }
    const sim = FD.sim;
    FD.poses.compute();
    FD.view.init(document.getElementById('viewport'));
    sim.loadScenario(FD.store.get('scenario', 'labor'));
    FD.ui.init();
    FD.view.setView('iso');
    FD.ui.demoFromUrl(); // Labor-Übersicht: Link „Demo“ = index.html?demo (Labor) bzw. ?demo=sort

    let last = performance.now();
    function frame(now) {
      const dt = Math.min(0.05, Math.max(0, (now - last) / 1000));
      last = now;
      try {
        FD.pad.tick(dt);
        FD.ui.tick(dt);
        FD.emit('frame', dt);
        sim.frame(dt);
        FD.view.sync();
        FD.view.render();
        FD.ui.update(now);
      } catch (e) {
        console.error(e);
      }
      requestAnimationFrame(frame);
    }
    requestAnimationFrame(frame);
  });
})();

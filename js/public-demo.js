/* MobileFR3DuoSim – öffentliche Demo-Fassung (nur im Build von tools/build-public-demo.js enthalten)
 *
 * Statt der Bedienoberfläche erscheint ein Startbildschirm mit den beiden Demos. Nach dem Beenden einer Demo (Esc,
 * „Demo beenden“) kommt wieder der Startbildschirm – Reiter, Steuerung des realen Roboters und Architektur sind
 * nicht erreichbar (vollständige Fassung nur im Labornetz).
 * Wird vor js/main.js geladen: ui.js ist da, init() und demoFromUrl() laufen erst danach.
 */
(function () {
  'use strict';
  const FD = window.FD;
  const U = FD.ui;
  const h = FD.h;
  const OVERVIEW = '../ARC-Labor/';

  // Reiter ohne Inhalt in dieser Fassung (Architektur-Daten nicht enthalten)
  for (let i = U.TOP.length - 1; i >= 0; i--) if (U.TOP[i].id === 'arch') U.TOP.splice(i, 1);

  let gate = null;
  function showGate(show) {
    if (!gate) {
      const demo = (kind, title, sub) =>
        h('button', { type: 'button', class: 'pd-btn', onclick: () => start(kind) }, h('b', null, '▶ ' + title), h('small', null, sub));
      gate = h(
        'div',
        { class: 'pd-gate', role: 'dialog', 'aria-label': 'Mobile FR3 Duo – Demo' },
        h(
          'div',
          { class: 'pd-card' },
          h('div', { class: 'pd-kicker' }, 'ARC · Automation, Robotics & Control · DHBW Stuttgart'),
          h('h1', null, 'Mobile FR3 Duo – Demo'),
          h(
            'p',
            null,
            'Simulation des mobilen Zweiarm-Manipulators: holonome Plattform (TMR) mit Hubachse und zwei Armen vom Typ Franka Research 3. ' +
              'Die vollständige Simulation mit allen Reitern und die Steuerung des realen Roboters sind nur im Labornetz verfügbar.'
          ),
          h(
            'div',
            { class: 'pd-btns' },
            demo('sort', 'Würfel sortieren & einlagern', 'Farbige Würfel in zwei Kisten sortieren, Kisten ins markierte Regalfach bringen'),
            demo('labor', 'Labor: Holen & Ablegen', 'Endlos-Missionen: Würfel zwischen den Tischen, Tablett und Kiste zweiarmig')
          ),
          h('p', { class: 'pd-hint' }, 'Im Browserfenster: Maus dreht, verschiebt und zoomt die Ansicht · ein Klick schaltet auf Vollbild · Esc beendet die Demo.'),
          h(
            'div',
            { class: 'pd-foot' },
            h('a', { href: OVERVIEW }, '← Labor-Übersicht'),
            h('span', null, 'Prof. Dr.-Ing. Frank Bender · DHBW Stuttgart · ', h('span', { class: 'version' }, FD.VERSION || ''))
          )
        )
      );
      document.body.appendChild(gate);
    }
    gate.classList.toggle('show', !!show);
  }
  function start(kind) {
    showGate(false);
    U.startDemo(kind);
  }

  // Nach dem Beenden der Demo wieder der Startbildschirm
  const stop = U.stopDemo;
  U.stopDemo = function () {
    stop.apply(this, arguments);
    showGate(true);
  };
  // Ohne ?demo im Link: Startbildschirm statt Bedienoberfläche
  const fromUrl = U.demoFromUrl;
  U.demoFromUrl = function () {
    if (new URLSearchParams(location.search).has('demo')) fromUrl.apply(this, arguments);
    else showGate(true);
  };
  document.documentElement.classList.add('public-demo');
})();

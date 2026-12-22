import {$, state} from './ui.js';

// What each tab shows, as columns. A view in several tabs is one card that moves to the open tab.
const TABS = {
  field: [['field'], ['signals', 'gamepads']],
  signals: [['signals']],
  events: [['commands'], ['events']],
};
const layoutKey = 'blackbox.layout.v2';
const strings = keys => Array.isArray(keys) ? [...new Set(keys.filter(key => typeof key === 'string'))].slice(0, 8) : [];

export function createLayout({seek, preparePlots}) {
  const card = key => document.querySelector(`[data-panel="${key}"]`);

  function selectTab(name, focus = false) {
    state.activeTab = name;
    for (const view of document.querySelectorAll('[data-panel]')) $('view-storage').append(view);
    const columns = [...$(`panel-${name}`).querySelectorAll('.view-column')];
    TABS[name].forEach((keys, i) => columns[i].append(...keys.map(card)));
    if (state.problemsOn) columns.at(-1).append(card('problems'));
    for (const tab of document.querySelectorAll('[role="tab"]')) {
      const selected = tab.dataset.view === name;
      tab.setAttribute('aria-selected', String(selected));
      tab.tabIndex = selected ? 0 : -1;
      $(tab.getAttribute('aria-controls')).hidden = !selected;
      if (selected && focus) tab.focus();
    }
    preparePlots();
    if (state.run) seek(state.time);
  }

  function saveLayout() {
    state.layout = {layers: state.charts.length ? state.charts.map(chart => [...chart.keys]) : state.layout?.layers,
      discrete: state.charts.length ? state.charts.map(chart => [...chart.discreteKeys]) : state.layout?.discrete,
      fieldActivity: $('field-activity-toggle').checked, fieldTurret: $('field-turret-toggle').checked, fieldElements: $('field-elements-toggle').checked, fieldFade: $('field-fade-toggle').checked, fieldShots: $('field-shots-toggle').checked, gamepads: $('gamepads-card').open};
    try { localStorage.setItem(layoutKey, JSON.stringify(state.layout)); } catch { /* Storage may be disabled. */ }
  }

  function wireTab(tab) {
    tab.onclick = () => selectTab(tab.dataset.view);
    tab.onkeydown = event => {
      const tabs = [...document.querySelectorAll('[role="tab"]')], index = tabs.indexOf(tab);
      let next;
      if (event.key === 'ArrowRight') next = (index + 1) % tabs.length;
      if (event.key === 'ArrowLeft') next = (index - 1 + tabs.length) % tabs.length;
      if (event.key === 'Home') next = 0;
      if (event.key === 'End') next = tabs.length - 1;
      if (next !== undefined) { event.preventDefault(); selectTab(tabs[next].dataset.view, true); }
    };
  }

  function initializeLayout() {
    document.querySelectorAll('[role="tab"]').forEach(wireTab);
    try {
      const saved = JSON.parse(localStorage.getItem(layoutKey));
      $('field-activity-toggle').checked = saved?.fieldActivity !== false;
      $('field-turret-toggle').checked = saved?.fieldTurret !== false;
      $('field-elements-toggle').checked = saved?.fieldElements !== false;
      $('field-fade-toggle').checked = saved?.fieldFade !== false;
      $('field-shots-toggle').checked = saved?.fieldShots !== false;
      $('gamepads-card').open = saved?.gamepads === true;
      if (Array.isArray(saved?.layers) && saved.layers.length) {
        state.layout = {layers: saved.layers.slice(0, 8).map(strings),
          discrete: Array.isArray(saved.discrete) ? saved.discrete.slice(0, 8).map(strings) : undefined};
      }
    } catch { /* Ignore an unavailable or outdated saved layout. */ }
    selectTab('field');
  }

  return {initializeLayout, saveLayout, selectTab};
}

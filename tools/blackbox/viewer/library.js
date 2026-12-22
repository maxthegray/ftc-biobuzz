import {minutes} from './core.mjs';
import {$, state, node, api, notice, runLabel, runDay, runClock, runDate, icon, iconButton} from './ui.js';
import {MAX_OVERLAYS} from './overlays.js';
import {EMPTY_LABELS, assignRun, dayOf, libraryDays, matchName, matchStart, matchTitle, runAlliance, runType} from './labels.mjs';

// The sidebar: every run by day, matches grouped, and the labels that say which is which.
export function createLibrary({openRun, toggleOverlay}) {
  let saves = 0, saving = Promise.resolve(), saveFailed = false, type = 'all', edited = null;
  // state.labels is the server's {revision, labels}; null while labels.json can't be read.
  const labels = () => state.labels?.labels ?? EMPTY_LABELS;
  const canLabel = () => state.labels && !state.shared;

  // Returns whether anything changed. A server that can't be reached throws and leaves the labels alone.
  async function loadLabels() {
    const before = saves;
    let loaded = null, problem = '';
    try { loaded = await api('/api/labels'); } catch (error) {
      if (error instanceof TypeError) throw error;
      problem = error.message;
    }
    if (before !== saves) return false;
    const changed = loaded?.revision !== state.labels?.revision;
    state.labels = loaded;
    $('labels-error').textContent = problem;
    $('labels-error').hidden = !problem;
    return changed;
  }

  // Saves run one after the other, each `edit` on a copy of what the last one stored.
  function change(edit) {
    saving = saving.then(async () => {
      if (!state.labels) return;
      const next = structuredClone(labels());
      try {
        edit(next);
        state.labels = await api('/api/labels', {method: 'POST', body: JSON.stringify({revision: state.labels.revision, labels: next})});
        saves++;
        if (saveFailed) notice();
        saveFailed = false;
      } catch (error) {
        notice(error.message, true);
        saveFailed = true;
        await loadLabels().catch(() => {});
      }
      render();
    });
  }

  const matchWith = (next, name) => next.matches.find(match => match.runs.includes(name));

  function labelRun(log, value) {
    if (value === 'new') {
      editMatch({day: dayOf(log.name), name: matchName(labels().matches, log.name), alliance: runAlliance(log.name), note: '', runs: [log.name]}, true);
    } else change(next => assignRun(next, log.name, value.startsWith('in ') ? matchWith(next, value.slice(3)) : value));
  }

  function editMatch(match, isNew = false) {
    edited = {match, isNew};
    $('match-title').textContent = isNew ? 'New match' : matchTitle(match);
    $('match-name').value = match.name;
    $('match-alliance').value = match.alliance;
    $('match-note').value = match.note;
    $('match-delete').hidden = isNew;
    $('match-editor').showModal();
    $('match-name').select();
  }

  $('match-form').onsubmit = () => {
    const {match, isNew} = edited;
    const fields = {name: $('match-name').value.trim(), alliance: $('match-alliance').value, note: $('match-note').value.trim()};
    change(next => {
      if (!isNew) { Object.assign(matchWith(next, match.runs[0]), fields); return; }
      const created = {...match, ...fields, runs: []};
      next.matches.push(created);
      for (const run of match.runs) assignRun(next, run, created);
    });
  };
  $('match-delete').onclick = () => {
    const [run] = edited.match.runs;
    $('match-editor').close();
    change(next => { next.matches = next.matches.filter(match => !match.runs.includes(run)); });
  };
  $('match-close').onclick = () => $('match-editor').close();
  // A cancelled "New match" leaves its run's menu on that choice until it is drawn again.
  $('match-editor').onclose = render;
  $('search').oninput = render;
  $('short-toggle').onclick = () => { state.showShort = !state.showShort; render(); };
  for (const button of $('type-filter').children) button.onclick = () => { type = button.dataset.type; render(); };

  function runRow(log) {
    const row = node('div', 'run-row'), button = node('button', 'run'), actions = node('span', 'run-actions');
    button.classList.toggle('selected', log.id === state.run?.id);
    button.classList.toggle('short', log.short);
    button.title = `${log.name} · ${(log.bytes / 1048576).toFixed(1)} MiB`;
    button.append(node('span', 'run-clock', runClock(log).slice(0, 5)), node('strong', '', runLabel(log.name)));
    if (state.newIds.has(log.id)) button.append(node('span', 'run-new', 'new'));
    button.append(node('span', 'run-length', !log.scanned ? '…' : log.drivenSec !== null ? minutes(log.drivenSec) : 'init only'));
    button.onclick = () => openRun(log.id);
    if (canLabel() && !log.uploaded && dayOf(log.name)) actions.append(labelMenu(log));
    if (log.id !== state.run?.id && state.run) {
      const overlay = state.overlays.find(item => item.id === log.id);
      const toggle = iconButton('plus', '', `run-overlay${overlay ? ' on' : ''}`);
      if (overlay) toggle.textContent = overlay.letter;
      if (overlay) toggle.style.setProperty('--run', `var(--overlay-${overlay.slot})`);
      toggle.title = overlay ? `Remove overlay ${overlay.letter}` : 'Overlay this run';
      toggle.setAttribute('aria-label', `${toggle.title}: ${runLabel(log.name)} ${runDate(log)}`);
      toggle.disabled = !overlay && state.overlays.length >= MAX_OVERLAYS;
      toggle.onclick = () => toggleOverlay(log.id);
      actions.append(toggle);
    }
    row.append(button, actions);
    return row;
  }

  // The flag on a run: a native menu under the icon.
  function labelMenu(log) {
    const menu = node('label', 'icon-button run-type'), select = node('select');
    const option = (parent, value, text) => { const item = node('option', '', text); item.value = value; parent.append(item); };
    menu.title = 'Label this run';
    select.setAttribute('aria-label', `Label ${runLabel(log.name)} ${runDate(log)}`);
    option(select, 'practice', 'Practice');
    option(select, 'test', 'Test');
    const sameDay = labels().matches.filter(match => match.day === dayOf(log.name)).sort((a, b) => matchStart(a) - matchStart(b));
    for (const match of sameDay) option(select, `in ${match.runs[0]}`, matchTitle(match));
    option(select, 'new', 'New match…');
    const current = matchWith(labels(), log.name);
    select.value = current ? `in ${current.runs[0]}` : runType(log, labels());
    select.onchange = () => labelRun(log, select.value);
    menu.append(icon('flag'), select);
    return menu;
  }

  function matchGroup({match, suggested, runs}) {
    const group = node('div', `match${suggested ? ' suggested' : ''}`), heading = node('div', 'match-heading');
    heading.append(node('strong', '', matchTitle(match)));
    if (suggested) {
      const confirm = node('button', 'button', 'Confirm'), dismiss = iconButton('close', 'Not a match: label its runs Practice');
      confirm.onclick = () => change(next => { next.matches.push(match); });
      dismiss.onclick = () => change(next => { for (const run of match.runs) assignRun(next, run, 'practice'); });
      heading.append(confirm, dismiss);
    } else if (canLabel()) {
      const edit = iconButton('more', `Edit ${matchTitle(match)}`);
      edit.onclick = () => editMatch(match);
      heading.append(edit);
    }
    group.append(heading);
    if (suggested || match.note) group.append(node('p', 'match-note', suggested ? 'Suggested match' : match.note));
    group.append(...runs.map(runRow));
    return group;
  }

  function dayHeading({day, first}) {
    const heading = node('div', 'run-day'), title = runDay(first);
    heading.append(node('span', '', first.uploaded && title !== 'Imported' ? `${title} · Imported` : title));
    if (canLabel() && day) {
      const on = labels().competitions.includes(day), button = node('button', 'text-button competition', 'Competition');
      if (!on) button.prepend(icon('plus'));
      button.setAttribute('aria-pressed', String(on));
      button.title = on ? 'Marked as a competition day. Click to unmark; saved matches stay.' : 'Mark as a competition day, to get its matches suggested';
      button.onclick = () => change(next => {
        next.competitions = on ? next.competitions.filter(other => other !== day) : [...next.competitions, day].sort();
      });
      heading.append(button);
    }
    return heading;
  }

  function render() {
    const {days, hidden} = libraryDays(state.logs, labels(), {type, search: $('search').value, showShort: state.showShort, openId: state.run?.id});
    for (const button of $('type-filter').children) button.setAttribute('aria-pressed', String(button.dataset.type === type));
    $('short-toggle').hidden = !hidden;
    $('short-toggle').textContent = state.showShort ? 'Hide short runs' : `Show ${hidden} short run${hidden === 1 ? '' : 's'}`;
    $('runs').replaceChildren(...days.flatMap(day => [dayHeading(day), ...day.items.map(item => item.match ? matchGroup(item) : runRow(item.log))]));
    if (!days.length) $('runs').append(node('p', 'empty', state.logs.length ? 'No run matches this filter.' : 'robot-logs is empty. Run make pull-logs, or open a WPILOG.'));
  }

  return {render, loadLabels};
}

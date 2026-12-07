import {shotsCsv, desmosRows, madeCount} from './core.mjs';
import {$, state, fmt, node, api, notice, runLabel, runDay, runClock} from './ui.js';

// The Shots table: one row per Shot Calibration burst, across runs.
export function createShots({openBurst}) {
  let rows = [], current = null;
  // Struck bursts are remembered in this browser by log name and burst; the logs never change.
  const struckKey = 'maxscope.struckShots', name = row => `${row.run}:${row.burst}`;
  const struck = new Set();
  try { for (const key of JSON.parse(localStorage.getItem(struckKey)) ?? []) struck.add(key); } catch { /* Storage may be disabled. */ }

  function strike(row) {
    row.struck = !row.struck;
    if (row.struck) struck.add(name(row)); else struck.delete(name(row));
    try { localStorage.setItem(struckKey, JSON.stringify([...struck])); } catch { /* Storage may be disabled. */ }
    render();
  }

  const inScope = row => $('shots-scope').value === 'all'
    || ($('shots-scope').value === 'day' && state.run && runDay({name: row.run}) === runDay(state.run))
    || row.runId === state.run?.id;
  const shown = () => rows.filter(inScope);
  const usable = () => desmosRows(shown(), Number($('shots-made').value));

  async function load() {
    try { rows = await api('/api/shots'); for (const row of rows) row.struck = struck.has(name(row)); render(); } catch (error) { notice(error.message, true); }
  }

  function render() {
    const visible = shown(), fit = new Set(usable());
    $('shots-body').replaceChildren();
    let run = null;
    for (const row of visible) {
      if (row.runId !== run) {
        run = row.runId;
        const heading = node('tr', 'shots-run'), cell = node('th', '', `${runLabel(row.run)} · ${runDay({name: row.run})} · ${runClock({name: row.run})}`);
        cell.colSpan = 9; heading.append(cell); $('shots-body').append(heading);
      }
      const line = node('tr', 'shot');
      line.classList.toggle('fit', fit.has(row));
      line.classList.toggle('current', current === `${row.runId}:${row.burst}`);
      line.classList.toggle('struck', row.struck);
      line.tabIndex = 0;
      const balls = node('td', 'shot-balls');
      for (const ball of row.balls) balls.append(node('span', ball === 'O' ? 'made' : 'missed', ball));
      if (!row.balls) balls.textContent = 'not marked';
      const distance = node('td', '', row.distanceIn === null ? 'no goal' : fmt(row.distanceIn, 1));
      if (!row.onTarget) distance.append(node('small', 'off-target', 'off target'));
      const burst = node('td', '', String(row.burst));
      if (row.notes) burst.prepend(node('span', 'shot-note', `${'⚑'.repeat(Math.min(row.notes, 4))} `));
      const action = node('td', 'shot-action'), toggle = node('button', 'text-button', row.struck ? 'Restore' : 'Strike');
      toggle.setAttribute('aria-label', `${toggle.textContent} burst ${row.burst}`);
      toggle.onclick = event => { event.stopPropagation(); strike(row); };
      toggle.onkeydown = event => event.stopPropagation();
      action.append(toggle);
      line.append(burst, distance, node('td', '', fmt(row.rpm, 0)),
        node('td', '', row.feedSec === null ? 'never fed' : fmt(row.feedRpm, 0)), node('td', '', fmt(row.lowestRpm, 0)),
        node('td', '', fmt(row.hood, 3)), balls, node('td', '', row.balls ? `${madeCount(row)}/${row.balls.length}` : '—'), action);
      const open = () => { current = `${row.runId}:${row.burst}`; render(); openBurst(row); };
      line.onclick = open;
      line.onkeydown = event => { if (event.key === 'Enter') open(); };
      $('shots-body').append(line);
    }
    $('shots-table').hidden = !visible.length;
    $('shots-empty').hidden = visible.length > 0;
    $('shots-empty').textContent = rows.length ? 'No bursts here. Show all runs to see the others.'
      : 'No bursts yet. Run Shot Calibration, then make pull-logs.';
    $('shots-copy').disabled = !fit.size;
    $('shots-copy').textContent = `Copy ${fit.size} for Desmos`;
    $('shots-csv').disabled = visible.every(row => row.struck);
  }

  $('shots-scope').onchange = $('shots-made').onchange = render;
  $('shots-copy').onclick = async () => {
    const picked = usable();
    try {
      await navigator.clipboard.writeText(picked.map(row => [row.distanceIn, row.rpm, row.hood].join('\t')).join('\n'));
      notice(`Copied ${picked.length} burst${picked.length === 1 ? '' : 's'}: distance, RPM, hood. Paste into an empty Desmos line.`);
    } catch (error) { notice(`Could not copy: ${error.message}`, true); }
  };
  $('shots-csv').onclick = () => {
    const link = node('a');
    link.href = URL.createObjectURL(new Blob([shotsCsv(shown())], {type: 'text/csv'}));
    link.download = 'shots.csv';
    link.click();
    URL.revokeObjectURL(link.href);
  };
  return {load, render};
}

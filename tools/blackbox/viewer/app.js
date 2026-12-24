import {finite, indexAt, sampleAt, moveStart, servoTurretAngles, activeCommandSpans, fieldView, channelOptions, discreteOptions, faultPattern, eventShown, buttonNames, alignmentAnchor, shiftSeries, adjacentProblem, problemsAt, timelineTicks, posePasses, nextPass, shotState, kingshotSaved, hiveTips, tipCount} from './core.mjs';
import {$, state, fmt, fmtTime, node, api, notice, refreshColors, runLabel, runDate, setIcon} from './ui.js';
import {createOverlays, shownOverlays} from './overlays.js';
import {createLibrary} from './library.js';
import {createCharts} from './charts.js';
import {createLayout} from './layout.js';
import {drawField, fieldInches, shotAt} from './field.js';
import {runShots, shotDetail, shotTotals, unknownBursts} from './shots.mjs';

const themeKey = 'blackbox.theme';
const {closePicker, renderCharts, loadCharts, applyPreset, preparePlots, drawCharts, syncWindow, follow, updateWindowControls} = createCharts({seek, saveLayout: () => saveLayout(), onWindow: () => drawField()});
const {initializeLayout, saveLayout, selectTab} = createLayout({seek, preparePlots});
// Everything that shows overlays redraws when one is added, removed, hidden, shifted or realigned;
// `reload` also fetches their samples for the graphs.
const overlays = createOverlays({downsample: poses => downsample(poses), onChange: (reload = true) => {
  overlays.render();
  if (!state.run) return;
  updateFieldView();
  renderMetrics();
  library.render();
  if (reload) loadCharts(); else { preparePlots(); drawCharts(); }
  seek(state.time);
}});

const library = createLibrary({openRun, toggleOverlay: id => overlays.toggle(id)});

// The newest pulled run worth opening: scanned, and not a short one. Null while it is still scanning.
function newestRun() {
  const newest = state.logs.find(log => !log.uploaded && (!log.scanned || !log.short));
  return newest?.scanned ? newest : null;
}

// Polled every few seconds, so make pull-logs shows up without a refresh. The newest run opens
// on first load, and again whenever one is pulled while you are looking at the newest (following
// is decided when a run opens, so a pull that is still being scanned doesn't break it).
async function refresh() {
  try {
    const [logs, labelsChanged] = await Promise.all([api('/api/logs'), library.loadLabels()]);
    const signature = list => list.map(log => `${log.id}:${log.scanned}`).join();
    const changed = labelsChanged || !state.knownIds || signature(logs) !== signature(state.logs.filter(log => !log.uploaded));
    if (state.knownIds) for (const log of logs) if (!state.knownIds.has(log.id)) state.newIds.add(log.id);
    state.knownIds = new Set([...(state.knownIds || []), ...logs.map(log => log.id)]);
    state.logs = [...state.logs.filter(log => log.uploaded), ...logs];
    if (changed) library.render();
    const newest = newestRun();
    if (newest && !state.openedOnce) openRun(newest.id);
    else if (newest && state.following && newest.id !== state.run?.id) { await openRun(newest.id); notice(`Opened the newest run, ${runLabel(newest.name)} · ${runDate(newest)}.`); }
    return logs.some(log => !log.scanned);
  } catch (error) { notice(error.message, true); return false; }
}

// Polling pauses while the tab is hidden and catches up as soon as it is shown.
async function poll(first = false) {
  clearTimeout(state.pollTimer);
  const scanning = first || !document.hidden ? await refresh() : false;
  if (state.shared) return;
  state.pollTimer = setTimeout(poll, scanning ? 1000 : 5000);
}
document.addEventListener('visibilitychange', () => { if (!document.hidden && !state.shared) poll(); });

async function openRun(id) {
  const generation = ++state.generation;
  state.openedOnce = true;
  state.following = id === newestRun()?.id;
  closePicker();
  stop();
  $('play').disabled = true;
  $('workspace').hidden = true;
  $('welcome').hidden = true;
  notice('Reading log…');
  try {
    const run = await api(`/api/log?id=${encodeURIComponent(id)}`);
    if (generation !== state.generation) return;
    state.run = run;
    state.time = 0;
    state.series = new Map(Object.entries(run.playback));
    state.window = [0, Math.max(run.endSec, 0.001)];
    state.follow = true;
    state.hoverTime = null;
    state.options = channelOptions(run.channels);
    state.discreteOptions = discreteOptions(run.channels);
    state.tips = hiveTips(run);
    state.events = [...(run.report.events || []), ...run.commandEvents, ...state.tips].sort((a, b) => a.tSec - b.tSec);
    state.problems = [];
    state.problemCounts = {};
    state.problemFilter = null;

    state.shots = runShots(run);
    state.eventSeries = state.events.map(event => [event.tSec, event]);
    run.loggedPose ??= run.playback.pose || [];
    run.playback.pose = run.loggedPose;
    showStart(firstPose(run.loggedPose));
    $('start-reset').hidden = true;
    state.trail = downsample(run.loggedPose);
    run.playback['Turret/servoAngleDeg'] = servoTurretAngles(run.playback);
    overlays.reopen();
    updateFieldView();
    $('field-turret-option').hidden = !run.playback['Turret/servoAngleDeg'].length && !run.playback['Turret/angleDeg']?.length;
    $('run-title').textContent = runLabel(run.name);
    $('run-title').title = run.name;
    $('run-status').textContent = run.report.truncated ? 'Partial log' : 'No readable samples';
    $('run-status').hidden = !run.report.truncated && !run.report.empty;
    $('run-status').classList.toggle('warning', run.report.truncated || run.report.empty);
    $('scrub').max = run.endSec;
    $('duration').textContent = fmtTime(run.endSec);
    $('duration').title = `Log ends at ${fmt(run.endSec)} s`;
    $('play').disabled = run.endSec <= 0;
    $('workspace').hidden = false;
    $('overlay-open').hidden = false;
    overlays.render();
    renderTimeline();
    renderActivity();
    renderShotMarks();
    renderTipMarks();
    renderMetrics();
    renderProblems();
    if (state.problemsOn) loadProblems();
    renderCommands();
    renderEvents();
    renderGamepads();
    renderCharts();
    library.render();
    // Op-mode start, or the first pose after it: the start event lands a loop before any sample.
    seek(Math.max(state.run.startSec ?? 0, run.loggedPose[0]?.[0] ?? 0));
    const warnings = [];
    if (run.report.truncated) warnings.push('The log ends mid-record. Everything before that is shown.');
    if (run.report.empty) warnings.push('The log has no readable samples.');
    if (!run.loggedPose.length) warnings.push('No pose channel, so the field is empty.');
    if (run.shotsError) warnings.push(run.shotsError);
    const unknown = unknownBursts(run);
    if (unknown.length) warnings.push(`shots.json has bursts this log doesn't: ${unknown.join(', ')}.`);
    if (run.report.commandHistoryLostRecords) warnings.push(`${run.report.commandHistoryLostRecords} command records were lost.`);
    notice(warnings.join(' '));
    if (state.layout?.layers) {
      state.charts.forEach((chart, i) => { chart.keys = state.layout.layers[i] || []; });
      await loadCharts();
    } else await applyPreset(state.charts[0], 'Overview');
  } catch (error) {
    if (generation !== state.generation) return;
    notice(error.message, true);
    $('welcome').hidden = false;
  }
}

// Battery and wiring resistance from tools/blackbox/battery.py; '—' when it couldn't be measured.
const resistance = report => report.batteryModel?.ok ? fmt(report.batteryModel.resistanceOhms * 1000, 0) : '—';

function resistanceDetail(model) {
  if (!model) return 'No current logged';
  if (!model.ok) return model.reason;
  const headroom = finite(model.headroomAmps) ? `8 V brownout at ~${fmt(model.headroomAmps, 0)} A` : '';
  return model.source === 'drive motors' ? [headroom, 'drive motors only'].filter(Boolean).join(' · ') : headroom;
}

function renderMetrics() {
  const report = state.run.report;
  const faults = (events = []) => events.filter(event => faultPattern.test(event.text)).length;
  const metrics = [
    ['Run length', fmt(state.run.endSec, 1), 's', `${(report.recordCount || 0).toLocaleString()} records`, run => fmt(run.endSec, 1)],
    ['Battery minimum', fmt(report.battery?.minV), 'V', `Start ${fmt(report.battery?.startV)} V`, run => fmt(run.report.battery?.minV)],
    ['Battery resistance', resistance(report), 'mΩ', resistanceDetail(report.batteryModel), run => resistance(run.report)],
    ['Loop p99', fmt(report.loop?.p99Ms), 'ms', `Peak ${fmt(report.loop?.maxMs)} ms`, run => fmt(run.report.loop?.p99Ms)],
    ['Fault events', String(faults(report.events)), '', `${state.run.channels.length} recorded channels`, run => String(faults(run.report.events))],
  ];
  const totals = run => shotTotals(runShots(run)), shots = totals(state.run), fraction = of => of ? `${of.made}/${of.total}` : '—';
  if (shots || shownOverlays().some(overlay => totals(overlay.run))) metrics.push(['Shots in', fraction(shots), shots?.unit ?? 'balls',
    !shots ? 'Not marked' : [shots.missed && `${shots.missed} missed`, shots.unclear && `${shots.unclear} unclear`, shots.unmarked && `${shots.unmarked} bursts not marked`].filter(Boolean).join(' · ') || 'None missed', run => fraction(totals(run))]);
  if ([state.run, ...shownOverlays().map(overlay => overlay.run)].some(tipCount)) {
    const tips = tipCount(state.run);
    metrics.push(['HIVE tips', tips?.value ?? '—', tips?.unit ?? '', tips ? 'Seen by the camera' : 'HIVE not seen', run => tipCount(run)?.value ?? '—']);
  }
  $('metrics').replaceChildren(...metrics.map(([label, value, unit, detail, of]) => {
    const item = node('div', 'metric');
    const number = node('strong', '', value);
    number.append(node('small', '', unit));
    item.append(node('div', 'label', label), number, node('div', 'detail', detail));
    const others = shownOverlays();
    if (others.length) item.append(node('div', 'metric-overlays'));
    for (const overlay of others) {
      const tag = node('span', 'metric-overlay');
      tag.style.setProperty('--run', `var(--overlay-${overlay.slot})`);
      tag.append(node('span', 'overlay-swatch', overlay.letter), node('span', '', `${of(overlay.run)}${unit ? ' ' + unit : ''}`));
      item.lastChild.append(tag);
    }
    return item;
  }));
}

async function loadProblems() {
  const generation = ++state.problemGeneration, id = state.run.id;
  state.problemsScanning = true;
  renderProblems();
  try {
    const result = await api(`/api/problems?id=${encodeURIComponent(id)}`);
    if (generation !== state.problemGeneration || !state.problemsOn || state.run?.id !== id) return;
    state.problems = result.problems;
    state.problemCounts = result.counts;
    state.problemsScanning = false;
    renderProblems();
    seek(state.time);
  } catch (error) {
    if (generation === state.problemGeneration) { state.problemsScanning = false; notice(error.message, true); renderProblems(); }
  }
}

function updateProblemsButton() {
  const count = state.problems.length;
  $('problems-toggle').textContent = !state.problemsOn ? 'Check faults' : state.problemsScanning ? 'Checking…' : `${count} flagged`;
  $('problems-toggle').setAttribute('aria-pressed', String(state.problemsOn));
  $('problems-toggle').title = state.problemsOn ? 'Hide faults' : 'Check battery, loop time, connections, localizer and commands. [ and ] step between faults.';
}

async function setProblems(on) {
  state.problemsOn = on;
  state.problemGeneration++;
  state.problems = [];
  state.problemCounts = {};
  state.problemFilter = null;
  state.problemsScanning = false;
  if (!state.run) return;
  selectTab(state.activeTab);
  renderProblems();
  seek(state.time);
  if (on) await loadProblems();
}

function renderProblems() {
  updateProblemsButton();
  const problems = state.problems;
  const kinds = new Map();
  for (const item of problems) kinds.set(item.kind, (kinds.get(item.kind) || 0) + 1);
  const truncated = Object.entries(state.problemCounts).filter(([kind, count]) => count > (kinds.get(kind) || 0));
  if (state.problemFilter && !kinds.has(state.problemFilter)) state.problemFilter = null;
  $('problem-count').textContent = state.problemsScanning ? '' : `${problems.length} flagged`;
  $('problem-count').classList.toggle('warning', problems.some(item => item.severity === 'fault'));
  $('problem-prev').disabled = $('problem-next').disabled = !problems.length;
  $('problem-kinds').replaceChildren(...[...kinds].map(([kind, count]) => {
    const chip = node('button', `button problem-kind ${problems.find(item => item.kind === kind).severity}`, `${kind} ${count}`);
    chip.setAttribute('aria-pressed', String(state.problemFilter === kind));
    chip.title = state.problemFilter === kind ? 'Show every fault' : `Show only ${kind.toLowerCase()}`;
    chip.onclick = () => { state.problemFilter = state.problemFilter === kind ? null : kind; renderProblems(); updateDetails(); };
    return chip;
  }));
  state.problemNodes = [];
  const shown = problems.filter(item => !state.problemFilter || item.kind === state.problemFilter);
  $('problems').replaceChildren(...shown.map(item => {
    const button = node('button', `problem ${item.severity}`);
    button.append(node('time', '', fmtTime(item.startSec)), node('strong', '', item.kind), node('span', '', item.detail));
    button.onclick = () => { stop(); seek(item.startSec); };
    state.problemNodes.push([item, button]);
    return button;
  }));
  if (!problems.length) $('problems').append(node('p', 'empty', state.problemsScanning ? 'Checking this run…' : 'None found. Checked battery, loop time, connections, localizer, pose jumps, fault events and commands.'));
  for (const [kind, count] of truncated) $('problems').append(node('p', 'empty', `${kind}: showing the first ${kinds.get(kind) || 0} of ${count}.`));
  renderMarkers();
}

// Each subsystem's status (server-derived spans), in the field header and as a row per subsystem
// under the timeline. No span means off; the color comes from the status.
const STATUS_COLORS = {Pushed: 'warning', Waiting: 'failure', Driving: 'neutral', 'Following path': 'layer-6', 'Holding pose': 'layer-2', Intaking: 'layer-5', Ejecting: 'layer-7',
  Feeding: 'layer-0', Reversing: 'layer-7', Firing: 'layer-4', 'Spinning up': 'layer-3', Ready: 'layer-5', Shooting: 'layer-4',
  Locked: 'layer-5', 'Locked (remembered)': 'layer-5', 'Locked (odometry)': 'layer-5', 'Camera aim': 'layer-0', 'Remembered aim': 'layer-2', 'Odometry aim': 'layer-6',
  Seeking: 'layer-3', Zeroing: 'layer-7', Holding: 'neutral'};
const statusColor = status => `var(--${STATUS_COLORS[status] || 'neutral'})`;

function renderActivity() {
  const length = Math.max(state.run.endSec, 0.001), {subsystems = [], spans = []} = state.run.status || {};
  document.querySelector('.scrub-wrap').style.setProperty('--rows', String(subsystems.length));
  $('scrub-activity').replaceChildren(...spans.map(span => {
    const bar = node('span', 'activity-span');
    bar.style.setProperty('--start', String(span.startSec / length));
    bar.style.setProperty('--span', String((span.endSec - span.startSec) / length));
    bar.style.setProperty('--row', String(subsystems.indexOf(span.subsystem)));
    bar.style.setProperty('--activity', statusColor(span.status));
    const waits = span.status !== 'Waiting' ? [] : (state.run.playback['Transfer/waitingOn'] || [])
      .filter(([tSec]) => tSec >= span.startSec && tSec < span.endSec).flatMap(([, value]) => value.split(', ').filter(Boolean));
    bar.title = `${fmtTime(span.startSec)} · ${span.subsystem}: ${span.status}${waits.length ? ` on ${[...new Set(waits)].join(', ')}` : ''} · ${fmt(span.endSec - span.startSec, 1)} s`;
    bar.onclick = () => { stop(); seek(span.startSec); };
    return bar;
  }));
}

function renderStatus() {
  const {subsystems = [], spans = []} = state.run.status || {};
  const now = subsystems.map(subsystem => [subsystem, spans.find(span => span.subsystem === subsystem && span.startSec <= state.time && state.time < span.endSec)?.status]);
  // Teleop's drive status is only Pushed; otherwise it's fine, not still.
  const teleop = (state.run.playback.driveMode || []).some(([, mode]) => mode === 'TELEOP');
  const text = now.map(pair => pair.join(':')).join('\n');
  if ($('field-activity').dataset.value === text) return;
  $('field-activity').dataset.value = text;
  $('field-activity').replaceChildren(...now.map(([subsystem, status]) => {
    const item = node('span', `activity${status ? '' : ' off'}`);
    if (status) item.style.setProperty('--activity', statusColor(status));
    item.append(node('small', '', subsystem), node('span', 'activity-value', status || (subsystem !== 'Drive' ? 'Off' : teleop ? 'OK' : 'Still')));
    return item;
  }));
}

// The shot at the playhead: why it isn't feeding, or what it skipped.
function renderShotState() {
  const at = channel => sampleAt(state.run.playback[channel], state.time);
  const off = [at('Turret/offAimDeg'), at('Turret/aimErrorDeg')].find(finite);
  const shot = shotState({shot: at('Transfer/shot'), waitingOn: at('Transfer/waitingOn'), skipping: at('Transfer/skipping')},
    {rpm: at('Shooter/smoothedRpm') ?? at('Shooter/rpm'), targetRpm: at('Shooter/targetRpm'), offAimDeg: off});
  $('shot-state').hidden = !$('field-activity-toggle').checked || !(state.run.playback['Transfer/shot'] || []).some(([, value]) => value);
  $('shot-state').dataset.tone = shot?.tone ?? '';
  if (!shot) return;
  $('shot-state-label').textContent = shot.label;
  $('shot-state-reasons').textContent = shot.reasons.join(' · ');
  const {playback} = state.run;
  const saved = kingshotSaved({shot: playback['Transfer/shot'], waitingOn: playback['Transfer/waitingOn'], skipping: playback['Transfer/skipping']}, state.time);
  $('shot-state-saved').textContent = !saved ? '' : saved.final && saved.sec < 0.05 ? 'saved no time' : `saved ${fmt(saved.sec, 1)} s${saved.final ? '' : ' so far'}`;
}

// Each burst with a known result, in its own row under the timeline.
function renderShotMarks() {
  const length = Math.max(state.run.endSec, 0.001), marked = state.shots.filter(shot => shot.balls.length);
  document.querySelector('.scrub-wrap').classList.toggle('with-shots', marked.length > 0);
  $('scrub-shots').replaceChildren(...marked.map(shot => {
    const mark = node('span', `shot-mark ${shot.result}`);
    mark.style.setProperty('--start', String(shot.tSec / length));
    mark.title = `${fmtTime(shot.tSec)} · ${shotDetail(shot)}`;
    mark.onclick = () => { stop(); seek(shot.tSec); };
    return mark;
  }));
}

// Each HIVE tip the camera saw, pointing to the CELL that went up: the far one is at the top of the map.
// The line before it is how long the camera hadn't seen that HIVE.
function renderTipMarks() {
  const length = Math.max(state.run.endSec, 0.001);
  document.querySelector('.scrub-wrap').classList.toggle('with-tips', state.tips.length > 0);
  $('scrub-tips').replaceChildren(...state.tips.map(tip => {
    const mark = node('span', `tip-mark ${tip.alliance.toLowerCase()} ${tip.side.toLowerCase()}`);
    mark.style.setProperty('--start', String(tip.tSec / length));
    mark.style.setProperty('--gap', String((tip.tSec - tip.afterSec) / length));
    mark.title = `${fmtTime(tip.tSec)} · ${tip.text}`;
    mark.onclick = () => { stop(); seek(tip.tSec); };
    return mark;
  }));
}

// Fault spans on the timeline.
function renderMarkers() {
  const length = Math.max(state.run.endSec, 0.001);
  $('scrub-markers').replaceChildren(...state.problems.map(item => {
    const marker = node('span', `scrub-marker ${item.severity}`);
    marker.style.setProperty('--start', String(item.startSec / length));
    marker.style.setProperty('--span', String(Math.max(0, item.endSec - item.startSec) / length));
    marker.title = `${fmtTime(item.startSec)} · ${item.kind}${item.detail ? ' · ' + item.detail : ''}`;
    marker.onclick = () => { stop(); seek(item.startSec); };
    return marker;
  }));
}

// The timeline's ticks, counted from the op-mode start.
function renderTimeline() {
  const length = Math.max(state.run.endSec, 0.001), width = $('ticks').clientWidth;
  if (!width) return;
  $('ticks').replaceChildren(...timelineTicks(length, state.run.startSec ?? 0, width).map(({tSec, label}) => {
    const tick = node('span', label === null ? 'tick' : 'tick major');
    tick.style.setProperty('--at', String(tSec / length));
    if (label !== null) tick.append(node('span', '', label));
    tick.classList.toggle('flip', (1 - tSec / length) * width < 30);
    return tick;
  }));
}

async function stepProblem(direction) {
  if (!state.problemsOn) await setProblems(true);
  const target = adjacentProblem(state.problems.filter(item => !state.problemFilter || item.kind === state.problemFilter), state.time, direction);
  if (target) { stop(); seek(target.startSec); }
}

// The robot trail is a drawing aid. Cursor pose always uses the full native series.
function downsample(poses) {
  const stride = Math.max(1, Math.ceil(poses.length / 6000));
  return poses.filter((point, i) => i % stride === 0 || i === poses.length - 1);
}

// The start pose inputs: they show where the run began and, when changed, move the whole path.
const firstPose = poses => poses.find(([, pose]) => Array.isArray(pose) && pose.slice(0, 3).every(finite))?.[1];
function showStart(pose) {
  $('start-x').value = pose ? pose[0].toFixed(1) : '';
  $('start-y').value = pose ? pose[1].toFixed(1) : '';
  $('start-h').value = pose ? (pose[2] * 180 / Math.PI).toFixed(1) : '';
}
function applyStart() {
  const run = state.run;
  if (!firstPose(run?.loggedPose || [])) return;
  const start = [Number($('start-x').value), Number($('start-y').value), Number($('start-h').value) * Math.PI / 180];
  run.playback.pose = moveStart(run.loggedPose, start);
  $('start-reset').hidden = run.playback.pose === run.loggedPose;
  state.trail = downsample(run.playback.pose);
  updateFieldView();
  drawField();
}
for (const id of ['start-x', 'start-y', 'start-h']) $(id).onchange = applyStart;
$('start-reset').onclick = () => { showStart(firstPose(state.run?.loggedPose || [])); applyStart(); };

function updateFieldView() {
  const poses = [...(state.run.playback.pose || []), ...state.overlays.flatMap(overlay => overlay.run?.playback.pose || [])];
  state.fieldView = fieldView(poses, state.run.fieldLengthIn);
}

function renderCommands() {
  const coverage = state.run.report.commandHistoryCoverage || 'none';
  const lost = state.run.report.commandHistoryLostRecords || 0;
  $('coverage').textContent = coverage === 'instrumented' ? 'Instrumented only' : coverage === 'all scheduled' ? 'Sampled' : 'Not recorded';
  $('coverage').classList.toggle('warning', lost > 0 || coverage === 'none');
  $('coverage-note').textContent = coverage === 'instrumented'
    ? `${lost ? `${lost} records lost. ` : ''}Unlogged commands are absent. FINISH means the command ended, not necessarily arrival.`
    : coverage === 'all scheduled' ? 'Legacy logs show sampled active commands; exact lifecycle bars are unavailable.'
    : 'This run has no command history. An empty timeline does not mean no commands ran.';
  $('commands').replaceChildren();
  state.commandCursors = [];
  // Legacy logs have no executions, so their bars are spans of the sampled active set.
  const playback = state.run.playback;
  const traced = state.run.report.commandExecutions || [];
  const runs = traced.length ? traced
    : activeCommandSpans(playback['commands/active']?.length ? playback['commands/active'] : playback['commands/running'], state.run.endSec);
  for (const run of runs) {
    const row = node('div', 'command');
    const label = node('div', 'command-label');
    label.append(node('span', '', run.id === undefined ? run.name : `#${run.id} ${run.name}`), node('span', '', run.outcome === 'SAMPLED' ? 'sampled' : run.outcome));
    const track = node('div', 'command-track');
    // Every command still running when the op-mode stops is aborted; that is not a failure.
    const stopped = run.outcome === 'ABORT' && run.detail === 'op-mode stop';
    const bar = node('button', `command-bar ${stopped ? '' : run.outcome.toLowerCase()}`);
    const length = Math.max(state.run.endSec, 0.001);
    bar.style.left = `${run.startSec / length * 100}%`;
    bar.style.width = `${Math.max(0, ((run.endSec ?? length) - run.startSec) / length * 100)}%`;
    bar.title = `${run.name} · ${fmtTime(run.startSec, 3)}–${fmtTime(run.endSec, 3)} · ${run.outcome}${run.detail ? '\n' + run.detail : ''}`;
    bar.setAttribute('aria-label', bar.title);
    bar.onclick = () => seek(run.startSec);
    const cursor = node('span', 'command-cursor');
    state.commandCursors.push(cursor);
    track.append(bar, cursor);
    row.append(label, track);
    $('commands').append(row);
  }
  if (!runs.length) $('commands').append(node('p', 'empty', 'No command history in this run.'));
}

function renderEvents() {
  $('events').replaceChildren();
  state.eventNodes = [];
  const filter = $('event-filter').value;
  const events = state.events.filter(event => eventShown(filter, event.text));
  // Render a bounded page; all events remain searchable through the time cursor.
  const current = indexAt(events.map(event => [event.tSec]), state.time);
  const start = Math.max(0, current - 100);
  const visible = events.slice(start, start + 500);
  if (events.length > 500) $('events').append(node('div', 'empty', `Showing ${start + 1}–${start + visible.length} of ${events.length} events around the cursor.`));
  for (const event of visible) {
    const button = node('button', `event${faultPattern.test(event.text) ? ' fault' : ''}`);
    button.append(node('time', '', fmtTime(event.tSec, 3)), node('span', '', event.text));
    const shot = state.shots.find(shot => shot.event === event);
    if (shot) button.append(node('strong', `shot-result ${shot.result ?? ''}`, shot.label));
    button.onclick = () => seek(event.tSec);
    $('events').append(button);
    state.eventNodes.push([event, button]);
  }
  if (!events.length) $('events').append(node('p', 'empty', {faults: 'No fault events in this run.', shots: 'No shots in this run.'}[filter] ?? 'No events in this run.'));
  state.eventPageTime = state.time;
}

function renderGamepads() {
  $('gamepads').replaceChildren();
  state.pads = [1, 2].map(number => {
    const pad = node('div', 'pad');
    const sticks = node('div', 'sticks');
    const dots = [0, 1].map(() => {
      const stick = node('div', 'stick'), dot = node('i');
      stick.append(dot); sticks.append(stick); return dot;
    });
    const data = node('div', 'pad-data');
    pad.append(node('div', 'pad-name', `Gamepad ${number}`), sticks, data);
    $('gamepads').append(pad);
    return {number, dots, data};
  });
}

// Hardware trouble at the playhead, under the field: [channel, bad value, label]. The camera reads
// unconnected while it boots, so it counts as unplugged only once it has connected, or if it never does.
const ALERTS = [['Limelight/connected', false, 'Camera unplugged'], ['Localizer/faulted', true, 'Odometry fault'],
  ['Drive/odometryFallback', true, 'Robot-centric fallback: no odometry'], ['Turret/encoderFault', true, 'Turret not following (jam?)']];

function renderAlerts() {
  const playback = state.run.playback;
  const alerts = ALERTS.filter(([channel, bad]) => {
    const series = playback[channel] || [];
    if (sampleAt(series, state.time) !== bad) return false;
    const connected = bad === false && series.find(([, value]) => value === true);
    return !connected || connected[0] <= state.time;
  }).map(([, , label]) => label);
  const text = alerts.join('\n');
  if ($('field-alerts').dataset.value === text) return;
  $('field-alerts').dataset.value = text;
  $('field-alerts').hidden = !alerts.length;
  $('field-alerts').replaceChildren(...alerts.map(label => node('span', 'field-alert', label)));
}

function updateDetails() {
  renderAlerts();
  const playback = state.run.playback;
  const active = sampleAt(playback['commands/active']?.length ? playback['commands/active'] : playback['commands/running'], state.time);
  const mode = sampleAt(playback.driveMode, state.time);
  $('field-activity').hidden = !$('field-activity-toggle').checked;
  renderStatus();
  renderShotState();
  $('active').textContent = `${mode || 'No drive mode recorded'}${active ? '\n' + active : ''}`;
  const progress = state.run.endSec ? state.time / state.run.endSec * 100 : 0;
  state.commandCursors.forEach(cursor => { cursor.style.left = `${progress}%`; });
  if (state.events.length > 500 && Math.abs(state.time - state.eventPageTime) > 5) renderEvents();
  const current = sampleAt(state.eventSeries, state.time);
  for (const [event, element] of state.eventNodes) element.classList.toggle('current', event === current);
  const flagged = new Set(problemsAt(state.problems, state.time));
  for (const [item, element] of state.problemNodes || []) element.classList.toggle('current', flagged.has(item));
  overlays.renderPoses();
  for (const pad of state.pads) {
    const axes = sampleAt(playback[`gamepad${pad.number}/axes`], state.time);
    const mask = sampleAt(playback[`gamepad${pad.number}/buttons`], state.time);
    pad.dots.forEach((dot, i) => {
      dot.style.left = `${50 + (finite(axes?.[i * 2]) ? axes[i * 2] : 0) * 38}%`;
      dot.style.top = `${50 - (finite(axes?.[i * 2 + 1]) ? axes[i * 2 + 1] : 0) * 38}%`;
      dot.style.opacity = axes ? '1' : '0';
    });
    const buttons = finite(mask) ? buttonNames.filter((_, i) => mask & (1 << i)).join(' ') || 'None' : 'Not recorded';
    pad.data.textContent = axes ? `L2 ${fmt(axes[4])}  R2 ${fmt(axes[5])}\nButtons: ${buttons}` : 'No input sample at this time';
  }
}

function seek(time) {
  if (!state.run) return;
  state.time = Math.max(0, Math.min(state.run.endSec, time));
  $('scrub').value = state.time;
  field3d.postMessage({type: 'time', runId: state.run.id, time: state.time});
  if (syncWindow()) updateWindowControls();
  $('time').textContent = fmtTime(state.time);
  $('time').title = `Log time ${fmt(state.time, 3)} s`;
  drawField(); drawCharts(); updateDetails();
  if (state.shotHint && !state.shotChips.some(({shot}) => shot === state.shotHint)) showShotHint(null);
}

function stop() {
  state.playing = false;
  cancelAnimationFrame(state.frame);
  setIcon($('play'), 'play', 'Play (Space)');
}

$('play').onclick = () => {
  if (state.playing) { stop(); return; }
  if (state.time >= state.run.endSec) seek(0);
  state.playing = true;
  setIcon($('play'), 'pause', 'Pause (Space)');
  let last = performance.now();
  const tick = now => {
    if (!state.playing) return;
    seek(state.time + (now - last) / 1000 * Number($('speed').value));
    last = now;
    if (state.time >= state.run.endSec) stop();
    else state.frame = requestAnimationFrame(tick);
  };
  state.frame = requestAnimationFrame(tick);
};
$('scrub').oninput = () => { stop(); seek(Number($('scrub').value)); };
$('event-filter').onchange = () => { renderEvents(); updateDetails(); };
$('field-activity-toggle').onchange = () => { saveLayout(); if (state.run) updateDetails(); };
$('field-turret-toggle').onchange = () => { saveLayout(); if (state.run) drawField(); };
$('gamepads-card').ontoggle = () => saveLayout();
document.addEventListener('pointerdown', event => {
  for (const menu of document.querySelectorAll('.menu[open]')) if (!menu.contains(event.target)) menu.open = false;
});
document.addEventListener('keydown', event => {
  if (event.key === 'Escape') for (const menu of document.querySelectorAll('.menu[open]')) menu.open = false;
});
$('field-elements-toggle').onchange = () => { saveLayout(); if (state.run) drawField(); };
$('field-shots-toggle').onchange = () => { saveLayout(); if (state.run) drawField(); };
$('field-fade-toggle').onchange = () => { saveLayout(); if (state.run) drawField(); };
// The experimental 3D page lives in its own tab: it opens on this run and time, then follows
// every seek through the 'blackbox' channel. Nothing else here knows it exists.
const field3d = new BroadcastChannel('blackbox');
$('field-3d').onclick = () => { if (state.run) $('field-3d').href = `/3d#run=${encodeURIComponent(state.run.id)}&t=${state.time}`; };
$('problems-toggle').onclick = () => setProblems(!state.problemsOn);
$('problem-prev').onclick = () => stepProblem(-1);
$('problem-next').onclick = () => stepProblem(1);
$('refresh').onclick = refresh;
$('field-zoom-reset').onclick = () => follow();
$('field').addEventListener('click', event => {
  if (!state.run) return;
  const shot = shotAt(event);
  if (shot) { stop(); seek(shot.tSec); return; }
  const point = fieldInches(event);
  if (!point) return;
  const passes = posePasses(state.run.playback.pose || [], point.at, point.radiusIn);
  const target = nextPass(passes, state.time);
  clearTimeout(state.fieldHintTimer);
  $('field-hint').hidden = false;
  $('field-hint').classList.remove('high');
  $('field-hint').textContent = !target ? 'The robot never came here'
    : passes.length === 1 ? `Here once, at ${fmtTime(target.atSec)}` : `Here ${passes.length} times · pass ${passes.indexOf(target) + 1}, at ${fmtTime(target.atSec)} · click again for the next`;
  state.fieldHintTimer = setTimeout(() => { $('field-hint').hidden = true; }, 4000);
  if (target) { stop(); seek(target.atSec); }
});
$('field').addEventListener('pointermove', event => {
  const point = state.run && fieldInches(event);
  $('field-mouse').textContent = point ? `X ${point.at[0].toFixed(1)}  Y ${point.at[1].toFixed(1)}` : '';
  showShotHint(state.run && shotAt(event), event.offsetY > $('field').clientHeight / 2);
});
$('field').addEventListener('pointerleave', () => { $('field-mouse').textContent = ''; showShotHint(null); });
// At the other end of the field from the pointer, so it never covers the counts around it.
function showShotHint(shot, high = false) {
  if (shot) {
    clearTimeout(state.fieldHintTimer);
    $('field-hint').textContent = shotDetail(shot);
    $('field-hint').classList.toggle('high', high);
    $('field-hint').hidden = false;
  } else if (state.shotHint) $('field-hint').hidden = true;
  state.shotHint = shot || null;
}
$('file').onchange = async event => {
  const file = event.target.files[0];
  if (!file) return;
  if (file.size > 256 * 1048576) { notice(`${file.name} is ${(file.size / 1048576).toFixed(0)} MiB. The limit is 256 MiB.`, true); return; }
  notice('Reading file…');
  try {
    const log = await api(`/api/upload?name=${encodeURIComponent(file.name)}`, {method: 'POST', body: file, headers: {'Content-Type': 'application/octet-stream'}});
    state.logs.unshift(log); library.render(); await openRun(log.id);
  } catch (error) { notice(error.message, true); }
  event.target.value = '';
};
document.addEventListener('keydown', event => {
  if ($('channel-picker').open || ['INPUT', 'SELECT', 'BUTTON', 'TEXTAREA', 'SUMMARY'].includes(event.target.tagName) || !state.run || $('workspace').hidden) return;
  if (event.code === 'Space') { event.preventDefault(); $('play').click(); }
  if (event.code === 'KeyF' && !event.metaKey && !event.ctrlKey) { event.preventDefault(); follow(); }
  if (event.code === 'BracketLeft' || event.code === 'BracketRight') { event.preventDefault(); stepProblem(event.code === 'BracketRight' ? 1 : -1); }
  if (event.code === 'ArrowLeft' || event.code === 'ArrowRight') {
    event.preventDefault(); stop(); seek(state.time + (event.code === 'ArrowRight' ? 1 : -1) * (event.shiftKey ? 1 : 0.02));
  }
});
function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  refreshColors();
  const next = theme === 'dark' ? 'light' : 'dark';
  setIcon($('theme-toggle'), theme === 'dark' ? 'sun' : 'moon', `Switch to ${next} theme`);
  if (state.run && !$('workspace').hidden) { drawField(); drawCharts(); }
}
$('theme-toggle').onclick = () => {
  const theme = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
  try { localStorage.setItem(themeKey, theme); } catch { /* Storage may be disabled. */ }
  applyTheme(theme);
};
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', event => {
  let saved = null;
  try { saved = localStorage.getItem(themeKey); } catch { /* Storage may be disabled. */ }
  if (!saved) applyTheme(event.matches ? 'dark' : 'light');
});
applyTheme(document.documentElement.dataset.theme === 'dark' ? 'dark' : 'light');
initializeLayout();
const redrawOnResize = new ResizeObserver(() => { if (state.run && !$('workspace').hidden) { renderTimeline(); preparePlots(); drawField(); drawCharts(); } });
redrawOnResize.observe($('workspace'));
redrawOnResize.observe(document.querySelector('.field-wrap'));
await poll(true);

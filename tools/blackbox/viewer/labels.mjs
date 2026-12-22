// What each run was: a match, practice or a test. robot-logs/labels.json holds what was set by hand,
// all of it by log file name, so it survives moving a log to archive/:
//   competitions: days ("2026-12-20"); types: {file name: "practice" | "test"};
//   matches: [{day, name, alliance, note, runs: [file names]}], a run being in one at most.
// Days and times are the hub clock's, which may be wrong: they only order and space the logs.
export const EMPTY_LABELS = {competitions: [], types: {}, matches: []};

// The op-modes in opmodes/diagnostics, and older ones since removed; core.test.mjs checks the folder.
const TEST_OP_MODES = /Test|Tuning|Calibration|Survey|Limits|Zeroer|HoodControl|DriveOnly/;
const MATCH_GAP_MS = 2 * 60 * 1000;

const opMode = name => name.split('-')[0];
export const runAlliance = name => opMode(name).match(/Red|Blue/)?.[0] ?? '';

// A log's day and when it was opened, from its file name.
function opened(name) {
  const stamp = name.match(/-(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})/)?.slice(1);
  if (!stamp) return {day: null, ms: null};
  const [year, month, date, ...clock] = stamp;
  return {day: `${year}-${month}-${date}`, ms: Date.UTC(year, month - 1, date, ...clock)};
}
export const dayOf = name => opened(name).day;

export function runType(log, labels) {
  if (log.uploaded) return null;
  if (labels.matches.some(match => match.runs.includes(log.name))) return 'match';
  return labels.types[log.name] ?? (TEST_OP_MODES.test(opMode(log.name)) ? 'test' : 'practice');
}

export const matchTitle = ({name, alliance}) => [name, alliance].filter(Boolean).join(' · ');
export const matchStart = match => Math.min(...match.runs.map(run => opened(run).ms));

// "Match 3" for a match starting with `run` after two others that day; the next free one if taken.
export function matchName(matches, run) {
  const others = matches.filter(match => match.day === dayOf(run));
  let number = 1 + others.filter(match => matchStart(match) < opened(run).ms).length;
  while (others.some(match => match.name === `Match ${number}`)) number++;
  return `Match ${number}`;
}

// Unsaved matches for the competition days: an auto that ran, the teleop opened within two minutes
// of its log ending, and teleop restarts as close behind. Runs in a match or typed by hand are left out.
export function suggestMatches(logs, labels) {
  return labels.competitions.flatMap(day => {
    const runs = logs.filter(log => !log.uploaded && dayOf(log.name) === day);
    if (runs.some(log => !log.scanned)) return [];
    const free = runs.filter(log => !(log.name in labels.types) && runType(log, labels) === 'practice')
      .map(log => { const start = opened(log.name).ms; return {log, start, end: start + (log.endSec ?? 0) * 1000}; })
      .sort((a, b) => a.start - b.start);
    const suggestions = [];
    let last = null, match = null;
    for (const run of free) {
      const {name, short} = run.log;
      if (!/TeleOp/.test(opMode(name))) {
        if (!short) { last = run; match = null; }
      } else if (last && run.start - last.end <= MATCH_GAP_MS) {
        if (!match) {
          const auto = last.log.name;
          match = {day, name: matchName([...labels.matches, ...suggestions], auto), alliance: runAlliance(auto) || runAlliance(name), note: '', runs: [auto]};
          suggestions.push(match);
        }
        match.runs.push(name);
        last = run;
      } else last = match = null;
    }
    return suggestions;
  });
}

// Moves a run to 'practice', 'test' or one of `labels.matches`. A match left without runs goes.
export function assignRun(labels, name, target) {
  for (const match of labels.matches) match.runs = match.runs.filter(run => run !== name);
  delete labels.types[name];
  if (typeof target === 'string') labels.types[name] = target; else target.runs.push(name);
  labels.matches = labels.matches.filter(match => match.runs.length);
}

// The sidebar's days, newest first as `logs` are. Each item is one run, or a match with those of its
// runs that pass the filters. `hidden` counts the short runs behind the toggle; a match's always show.
export function libraryDays(logs, labels, {type = 'all', search = '', showShort = false, openId = null} = {}) {
  const items = new Map(), days = new Map();
  const add = suggested => match => { const item = {match, suggested, runs: []}; for (const run of match.runs) items.set(run, item); };
  labels.matches.forEach(add(false));
  if (type === 'all' || type === 'match') suggestMatches(logs, labels).forEach(add(true));
  let hidden = 0;
  for (const log of logs) {
    const item = log.uploaded ? null : items.get(log.name);
    const text = item ? `${log.name} ${matchTitle(item.match)} ${item.match.note}` : log.name;
    if (!text.toLowerCase().includes(search.toLowerCase())) continue;
    if (type !== 'all' && !item?.suggested && runType(log, labels) !== type) continue;
    if (!item && log.short) {
      hidden++;
      if (!showShort && log.id !== openId) continue;
    }
    const day = dayOf(log.name), key = log.uploaded ? `imported ${day}` : day;
    if (!days.has(key)) days.set(key, {day: log.uploaded ? null : day, first: log, items: []});
    if (!item) days.get(key).items.push({log});
    else if (item.runs.push(log) === 1) days.get(key).items.push(item);
  }
  return {days: [...days.values()], hidden};
}

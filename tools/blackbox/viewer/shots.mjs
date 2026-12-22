import {finite} from './core.mjs';

// Which balls went in. robot-logs/shots.json holds what was read off a match video, by log file name:
//   {file name: [{burst, balls: [{result, leftSec?, note?}]}]}
// burst is the number in the log's BURST line, and balls is empty when it fired none. A ball's result
// is "made", "missed" or "unclear", leftSec is when it left the robot, from the op-mode start (without it,
// when its burst started), and note says how it missed. A burst that isn't listed is unknown, never a miss.
// Bursts marked on a gamepad (MADE, HIGH and LOW events) count as one ball, unless the video has them.
const FEED = /^BURST (\d+) .*\brpm=/;
const MARK = /^(MADE|HIGH|LOW) (\d+) /;
const MARKS = {MADE: ['made', 'in'], HIGH: ['missed', 'high'], LOW: ['missed', 'low']};
// About how long a ball took from the turret to the CELL in the Dec 20 Playoff 3 video.
export const FLIGHT_SEC = 0.7;
export const LANDED_SEC = 1;

const value = (text, name) => { const found = Number(text.match(new RegExp(`\\b${name}=(-?[\\d.]+)`))?.[1]); return finite(found) ? found : null; };
const count = (balls, result) => balls.filter(ball => ball.result === result).length;

// Every burst the run fed, with its result: "made" (all in), "missed", "unclear", "none" (fired nothing)
// or null (not marked).
export function runShots(run) {
  const events = run.report.events || [];
  const seen = new Map((run.shots || []).map(({burst, balls}) => [burst, balls]));
  const marks = new Map();
  for (const {text} of events) { const mark = text.match(MARK); if (mark) marks.set(Number(mark[2]), MARKS[mark[1]]); }
  return events.flatMap(event => {
    const number = event.text.match(FEED)?.[1];
    if (!number) return [];
    const burst = Number(number), of = name => value(event.text, name);
    const shot = {burst, event, tSec: event.tSec, distance: of('distance'), rpm: of('rpm'), target: of('target'), aimError: of('aimError'), source: null, balls: []};
    if (seen.has(burst)) {
      const balls = seen.get(burst).map(ball => ({...ball, leftSec: finite(ball.leftSec) ? ball.leftSec + (run.startSec ?? 0) : event.tSec}));
      const result = !balls.length ? 'none' : count(balls, 'missed') ? 'missed' : count(balls, 'unclear') ? 'unclear' : 'made';
      return [{...shot, source: 'video', balls, result, label: balls.length ? `${count(balls, 'made')}/${balls.length}` : 'no ball'}];
    }
    if (!marks.has(burst)) return [{...shot, result: null, label: 'not marked'}];
    const [result, label] = marks.get(burst);
    return [{...shot, source: 'gamepad', result, label, balls: [{result, leftSec: event.tSec}]}];
  });
}

export function unknownBursts(run) {
  const fed = new Set(runShots(run).map(shot => shot.burst));
  return (run.shots || []).map(({burst}) => burst).filter(burst => !fed.has(burst));
}

export function shotTotals(shots) {
  const video = shots.some(shot => shot.source === 'video' && shot.balls.length);
  const balls = shots.filter(shot => shot.source === (video ? 'video' : 'gamepad')).flatMap(shot => shot.balls);
  if (!balls.length) return null;
  return {made: count(balls, 'made'), missed: count(balls, 'missed'), unclear: count(balls, 'unclear'), total: balls.length,
    unmarked: shots.filter(shot => shot.result === null).length, unit: video ? 'balls' : 'bursts'};
}

export function shotDetail({burst, source, result, label, balls, distance, rpm, target, aimError}) {
  const outcome = source === 'video' && balls.length ? `${count(balls, 'made')} of ${balls.length} in` : source === 'gamepad' ? `marked ${result === 'made' ? 'made' : `too ${label}`}` : label;
  return [`Burst ${burst}`, outcome, distance !== null && `${distance.toFixed(0)} in. away`,
    rpm !== null && `${rpm.toFixed(0)} rpm${target === null ? '' : ` (target ${target.toFixed(0)})`}`,
    aimError !== null && `aim off ${Math.abs(aimError).toFixed(1)}°`,
    ...balls.filter(ball => ball.note).map(ball => `${ball.result}: ${ball.note}`)].filter(Boolean).join(' · ');
}

// The balls to draw at [time]: how far along each is (0 to 1), and for how long it has been there.
export function ballsAt(shots, time) {
  return shots.flatMap(shot => shot.balls.flatMap(ball => {
    const age = time - ball.leftSec;
    return age < 0 || age >= FLIGHT_SEC + LANDED_SEC ? []
      : [{shot, ball, fraction: Math.min(1, age / FLIGHT_SEC), landedSec: Math.max(0, age - FLIGHT_SEC)}];
  }));
}

// Where the turret pointed, as far as the CELL was: from turretAim, in field inches.
export function shotLine({distance}, aim) {
  const length = aim?.goalDistanceIn ?? distance;
  if (!aim || length === null) return null;
  const {origin: [x, y], cameraBearing} = aim;
  return [[x, y], [x + Math.cos(cameraBearing) * length, y + Math.sin(cameraBearing) * length]];
}

// Moves each count (centred on x, y) down until it clears the ones before it, or up when that would
// take it past [bottom].
export function placeChips(chips, bottom, gap = 2) {
  const placed = [];
  const clear = (chip, y, direction) => {
    const covered = () => placed.find(other => Math.abs(other.x - chip.x) < (other.w + chip.w) / 2 && Math.abs(other.y - y) < (other.h + chip.h) / 2);
    for (let other = covered(); other; other = covered()) y = other.y + direction * ((other.h + chip.h) / 2 + gap);
    return y;
  };
  for (const chip of chips) {
    const lowest = bottom - chip.h / 2, down = clear(chip, chip.y, 1);
    placed.push({...chip, y: down <= lowest ? down : clear(chip, Math.min(chip.y, lowest), -1)});
  }
  return placed;
}

import {CHANNEL_NOTES} from './channel-notes.mjs';

export const finite = v => typeof v === 'number' && Number.isFinite(v);

export function indexAt(series, time) {
  let lo = 0, hi = series.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (series[mid][0] <= time) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

export function sampleAt(series = [], time) {
  const index = indexAt(series, time);
  return index < 0 ? null : series[index][1];
}

export function fieldPoint(pose, view, left, top, size) {
  // Only map Cartesian coordinates to screen pixels; no field rotation or unit conversion.
  return [left + (pose[0] - view.minX) / view.span * size, top + (1 - (pose[1] - view.minY) / view.span) * size];
}

// Half the side of the robot marker drawn on the field.
export const ROBOT_HALF_IN = 8;
// The field draws only the last few seconds of the path, fading out behind the robot.
export const TRAIL_SECONDS = 3;

// The pose series moved rigidly so its first valid pose lands on [start] ([x, y, heading rad]):
// every pose turns about that first one by the heading change, then shifts with it. For a run
// that began somewhere other than where the op-mode assumed. Returns [poses] when nothing moves.
export function moveStart(poses, start) {
  const first = poses.find(([, pose]) => Array.isArray(pose) && pose.slice(0, 3).every(finite))?.[1];
  if (!first || !start.every(finite)) return poses;
  const turn = start[2] - first[2], dx = start[0] - first[0], dy = start[1] - first[1];
  if (turn === 0 && dx === 0 && dy === 0) return poses;
  const cos = Math.cos(turn), sin = Math.sin(turn);
  return poses.map(([time, pose]) => {
    if (!Array.isArray(pose) || !pose.slice(0, 3).every(finite)) return [time, pose];
    const x = pose[0] - first[0], y = pose[1] - first[1];
    return [time, [start[0] + x * cos - y * sin, start[1] + x * sin + y * cos, pose[2] + turn, ...pose.slice(3)]];
  });
}

// How far past a wall the robot's centre may be and still count as on the field.
export const OFF_FIELD_IN = 0.5;

// Square view over the field, in whole field tiles. A side grows only for poses whose centre is off
// the field there, and then holds the whole drawn body: near a wall its corners are always a little
// over, since the marker isn't a measured footprint. Each side grows by at most `maxExtraFields`
// field lengths so a pose glitch can't shrink the field to a dot.
export function fieldView(poses, length, maxExtraFields = 1) {
  const tile = length / 6, cap = 6 * maxExtraFields;
  let minX = 0, maxX = length, minY = 0, maxY = length;
  for (const [, pose] of poses) {
    if (!Array.isArray(pose) || !finite(pose[0]) || !finite(pose[1])) continue;
    const reach = finite(pose[2]) ? ROBOT_HALF_IN * (Math.abs(Math.cos(pose[2])) + Math.abs(Math.sin(pose[2]))) : ROBOT_HALF_IN * Math.SQRT2;
    if (pose[0] < -OFF_FIELD_IN) minX = Math.min(minX, pose[0] - reach);
    if (pose[0] > length + OFF_FIELD_IN) maxX = Math.max(maxX, pose[0] + reach);
    if (pose[1] < -OFF_FIELD_IN) minY = Math.min(minY, pose[1] - reach);
    if (pose[1] > length + OFF_FIELD_IN) maxY = Math.max(maxY, pose[1] + reach);
  }
  const tiles = (lo, hi) => [Math.max(-cap, Math.floor((lo + OFF_FIELD_IN) / tile)), Math.min(6 + cap, Math.ceil((hi - OFF_FIELD_IN) / tile))];
  const x = tiles(minX, maxX), y = tiles(minY, maxY);
  const count = Math.max(x[1] - x[0], y[1] - y[0]);
  const low = ([lo, hi]) => lo - Math.floor((count - (hi - lo)) / 2);
  return {minX: low(x) * tile, minY: low(y) * tile, span: count * tile, tile, tiles: count};
}

// RobotConfig.Turret.AXIS_FORWARD_IN: the turret's rotation axis, forward of the robot's centre.
export const TURRET_AXIS_FORWARD_IN = 26 / 25.4;

// The turret's angle over the run, degrees CCW from the robot's front, from what the servos were
// told: the first servo's position back through the logged calibration (TurretSubsystem
// .writeHardware), then TurretSubsystem's servo model: each command takes effect servoLagMs
// later and the turret turns toward it at maxTurretDegPerS.
export function servoTurretAngles(playback) {
  const positions = playback['Turret/servoPosition'] || [];
  const config = (name, time) => sampleAt(playback[`Turret/config/${name}`], time);
  const commands = [];
  for (const [time, position] of positions) {
    const forward = config('forwardPosition', time), perPosition = config('degPerPosition', time);
    if ([position, forward, perPosition].every(finite)) commands.push([time, (position - forward) * perPosition]);
  }
  const angles = [];
  let angle = null, previous = null;
  for (const [time] of commands) {
    const lagSec = (config('servoLagMs', time) ?? 0) / 1e3, rate = config('maxTurretDegPerS', time);
    if (angle === null) angle = commands[0][1];
    else {
      const commanded = sampleAt(commands, previous - lagSec) ?? commands[0][1];
      const step = finite(rate) ? rate * (time - previous) : Infinity;
      angle += Math.max(-step, Math.min(step, commanded - angle));
    }
    previous = time;
    angles.push([time, angle]);
  }
  return angles;
}

// The turret angle to draw: modelled from the servo commands where the log has them.
// With the turret encoder (Turret/measuredDeg logged), the robot's own Turret/angleDeg is the measured angle:
// the servo model is several degrees off under load, which put the tags and the goal line in different frames.
const encoderLogged = playback => (playback['Turret/measuredDeg'] || []).some(([, value]) => finite(value));
const turretAngles = playback => !encoderLogged(playback) && playback['Turret/servoAngleDeg']?.length ? playback['Turret/servoAngleDeg'] : playback['Turret/angleDeg'];

// The turret at [time] on the field: the logged angles are degrees CCW from the robot's front, so
// each becomes a field bearing by adding the pose heading. angleDeg is where the camera points, by
// the encoder, else servoTurretAngles (or the robot's own Turret/angleDeg in logs without servo positions); goalAngleDeg is where the goal is (NaN with no goal in view), and
// goalDistanceIn places it while the camera sees, or the turret remembers, the CELL opening's centre.
export function turretAim(pose, playback, time) {
  const angleDeg = sampleAt(turretAngles(playback), time);
  if (!Array.isArray(pose) || !pose.slice(0, 3).every(finite) || !finite(angleDeg)) return null;
  const [x, y, heading] = pose;
  const origin = [x + Math.cos(heading) * TURRET_AXIS_FORWARD_IN, y + Math.sin(heading) * TURRET_AXIS_FORWARD_IN];
  const bearing = deg => heading + deg * Math.PI / 180;
  const finiteAt = name => { const value = sampleAt(playback[name], time); return finite(value) ? value : null; };
  const targetDeg = finiteAt('Turret/targetDeg'), goalDeg = finiteAt('Turret/goalAngleDeg');
  const goalBearing = goalDeg === null ? null : bearing(goalDeg);
  const goalDistanceIn = goalDeg === null ? null : finiteAt('Turret/goalDistanceIn');
  const goalPoint = goalDistanceIn === null ? null
    : [origin[0] + Math.cos(goalBearing) * goalDistanceIn, origin[1] + Math.sin(goalBearing) * goalDistanceIn];
  return {origin, angleDeg, cameraBearing: bearing(angleDeg), targetDeg, goalDeg, goalBearing, goalDistanceIn, goalPoint};
}

// RobotConfig.Turret: the Limelight lens ahead of the turret axis, and its pitch above horizontal.
export const LIMELIGHT_FORWARD_OF_AXIS_IN = 120 / 25.4;
export const LIMELIGHT_PITCH_UP_DEG = 40;

// Every AprilTag in the Limelight frame shown at [time], on the field. The frame's image is
// frameAgeMs old, so it is placed from the pose and turret angle at capture. A tag with a
// Full 3D centre gets a point (CameraPoint.forwardOfTurretIn ahead of the axis, x to its right);
// one without only a bearing, from its tx (positive right).
export function tagSightings(playback, time) {
  const ids = sampleAt(playback['Limelight/tags/id'], time);
  if (!Array.isArray(ids) || !ids.length) return [];
  const ageMs = sampleAt(playback['Limelight/frameAgeMs'], time);
  const capture = time - (finite(ageMs) ? ageMs / 1e3 : 0);
  const pose = sampleAt(playback.pose, capture), angleDeg = sampleAt(turretAngles(playback), capture);
  if (!Array.isArray(pose) || !pose.slice(0, 3).every(finite) || !finite(angleDeg)) return [];
  const [x, y, heading] = pose, yaw = heading + angleDeg * Math.PI / 180;
  const origin = [x + Math.cos(heading) * TURRET_AXIS_FORWARD_IN, y + Math.sin(heading) * TURRET_AXIS_FORWARD_IN];
  const pitch = LIMELIGHT_PITCH_UP_DEG * Math.PI / 180;
  const column = name => sampleAt(playback[`Limelight/tags/${name}`], time) || [];
  const tx = column('txDegrees'), cx = column('xInches'), cy = column('yInches'), cz = column('zInches');
  return ids.map((id, i) => {
    const bearing = yaw - (finite(tx[i]) ? tx[i] : 0) * Math.PI / 180;
    if (![cx[i], cy[i], cz[i]].every(finite)) return {id, origin, bearing, point: null};
    const forward = cz[i] * Math.cos(pitch) + cy[i] * Math.sin(pitch) + LIMELIGHT_FORWARD_OF_AXIS_IN, left = -cx[i];
    const point = [origin[0] + Math.cos(yaw) * forward - Math.sin(yaw) * left, origin[1] + Math.sin(yaw) * forward + Math.cos(yaw) * left];
    return {id, origin, bearing: Math.atan2(point[1] - origin[1], point[0] - origin[0]), point};
  });
}

export function scalarSeries(series, component = null, scale = 1) {
  return series.map(([t, value]) => {
    const scalar = component === null ? value
      : component === 'speed' ? (finite(value?.[0]) && finite(value?.[1]) ? Math.hypot(value[0], value[1]) : null)
      : value?.[component];
    return [t, typeof scalar === 'boolean' ? Number(scalar) : finite(scalar) ? scalar * scale : null];
  });
}

// The lowest and highest samples in [start, end], each as [time, value]; ties keep the earliest.
export function extremes(series, start, end) {
  let min = null, max = null;
  for (let i = Math.max(0, indexAt(series, start)); i < series.length && series[i][0] <= end; i++) {
    const point = series[i];
    if (point[0] < start || !finite(point[1])) continue;
    if (!min || point[1] < min[1]) min = point;
    if (!max || point[1] > max[1]) max = point;
  }
  return min && {min, max};
}

export function plotPoints(series, start, end, buckets = 600) {
  if (!series.length || end <= start) return [];
  const first = Math.max(0, indexAt(series, start));
  const last = Math.min(series.length - 1, indexAt(series, end) + 1);
  const result = [];
  let group = [], previousBucket = -1;
  const flush = () => {
    if (!group.length) return;
    let min = group[0], max = group[0];
    for (const point of group) {
      if (point[1] < min[1]) min = point;
      if (point[1] > max[1]) max = point;
    }
    const chosen = [...new Set([group[0], min, max, group.at(-1)])].sort((a, b) => a[0] - b[0]);
    result.push(...chosen);
    group = [];
  };
  for (let i = first; i <= last; i++) {
    const point = series[i];
    const bucket = Math.floor((point[0] - start) / (end - start) * buckets);
    if (!finite(point[1])) {
      flush();
      if (result.at(-1)?.[1] !== null) result.push([point[0], null]);
    } else {
      if (bucket !== previousBucket) flush();
      group.push(point);
    }
    previousBucket = bucket;
  }
  flush();
  return result;
}

export function channelOptions(channels) {
  const axes = ['Left stick X', 'Left stick Y', 'Right stick X', 'Right stick Y', 'Left trigger', 'Right trigger'];
  const wheels = ['leftFront', 'rightFront', 'leftRear', 'rightRear'];
  const labels = {pose: ['X', 'Y', 'Heading'], velocity: ['X velocity', 'Y velocity', 'Angular velocity'],
    'gamepad1/axes': axes, 'gamepad2/axes': axes, 'Drive/motors/power': wheels, 'Drive/motors/velocityTps': wheels,
    'BlackBox/traction/wheels': ['Forward', 'Left', 'Turn'], 'BlackBox/traction/pinpoint': ['Forward', 'Left', 'Turn']};
  // Speed is derived: the magnitude of the field-frame translational velocity.
  const derived = {velocity: {speed: 'Speed'}};
  return channels.flatMap(channel => {
    if (!['double', 'int64', 'boolean', 'double[]'].includes(channel.type)) return [];
    const components = channel.type === 'double[]' ? Array.from({length: channel.components}, (_, i) => i) : [null];
    if (channel.type === 'double[]' && channel.components >= 2) components.push(...Object.keys(derived[channel.name] ?? {}));
    return components.map(component => {
      const name = channel.name;
      let unit = '', scale = 1;
      if (name === 'pose') unit = component === 2 ? 'rad' : 'in';
      else if (name === 'velocity' || name.startsWith('BlackBox/traction/')) unit = component === 2 ? 'rad/s' : 'in/s';
      else if (name.startsWith('loop/') && name.endsWith('Nanos')) { unit = 'ms'; scale = 1e-6; }
      else if (name === 'battery' || name.endsWith('Volts') || name.endsWith('/volts')) unit = 'V';
      else if (name.endsWith('Amps')) unit = 'A';
      else if (/Rad$/.test(name)) unit = 'rad';
      else if (/In$/.test(name)) unit = 'in';
      else if (/Ms$/.test(name)) unit = 'ms';
      else if (/Deg$|Degrees$/.test(name)) unit = 'deg';
      else if (/Fps$|Hz$/i.test(name)) unit = 'Hz';
      else if (/Tps$/.test(name)) unit = 'ticks/s';
      else if (/rpm$/i.test(name)) unit = 'rpm';
      const componentLabel = component === null ? null
        : String(derived[name]?.[component] ?? labels[name]?.[component] ?? component);
      const suffix = componentLabel === null ? '' : ` / ${componentLabel}`;
      return {key: `${name}::${component ?? ''}`, name, component, componentLabel, unit, scale, label: name + suffix,
        note: CHANNEL_NOTES[name] ?? '', constant: Boolean(channel.constant)};
    });
  });
}

// Channels hardly anyone graphs: settings, loop timing details (the loop's own time stays), and
// whatever held one value all run.
const isRare = ({name, constant}) => constant || name.includes('/config/') || (name.endsWith('Nanos') && name !== 'loop/totalNanos');
export const splitChannels = options => ({common: options.filter(option => !isRare(option)), rare: options.filter(isRare)});

// Every word of the query, in a channel's name or its description; name matches come first.
export function matchChannels(options, query) {
  const words = query.toLowerCase().split(/\s+/).filter(Boolean);
  const has = text => words.every(word => text.toLowerCase().includes(word));
  const named = options.filter(option => has(option.label));
  return [...named, ...options.filter(option => !named.includes(option) && has(`${option.label} ${option.note}`))];
}

// Whole words, so "schedule default Drive" isn't a FAULT. Matches the server's problem rule.
export const faultPattern = /\b(?:FAULT|CRASH|FAIL(?:ED|URE)?|LOST|INCOMPLETE|DISABLED|OVERRUN)\b/i;
const shotPattern = /^(?:BURST|MADE|HIGH|LOW) \d/;
export const eventShown = (filter, text) => filter === 'faults' ? faultPattern.test(text) : filter === 'shots' ? shotPattern.test(text) : true;

export function channelTree(options) {
  const root = {children: new Map(), options: []};
  for (const option of options) {
    const parts = option.name.split('/');
    if (option.componentLabel !== null) parts.push(option.componentLabel);
    let current = root;
    for (const part of parts) {
      if (!current.children.has(part)) current.children.set(part, {name: part, children: new Map(), options: []});
      current = current.children.get(part);
    }
    current.options.push(option);
  }
  return root;
}

// A graph's left and right margins in CSS pixels. Unit scales alternate left, right, left, …;
// each scale past the first on a side sits further out and widens that margin.
export const OUTER_AXIS_WIDTH = 42;
export function plotMargins(axisCount) {
  return [45 + Math.max(0, Math.ceil(axisCount / 2) - 1) * OUTER_AXIS_WIDTH,
    45 + Math.max(0, Math.floor(axisCount / 2) - 1) * OUTER_AXIS_WIDTH];
}

export function plotBounds(layers, axis, end) {
  let min = Infinity, max = -Infinity;
  for (const layer of layers) {
    if (layer.axis !== axis || !layer.visible) continue;
    for (const [time, value] of layer.points) {
      if (finite(value) && time <= end) { min = Math.min(min, value); max = Math.max(max, value); }
    }
  }
  if (!finite(min)) { min = 0; max = 1; }
  const padding = (max - min) * 0.12 || Math.max(Math.abs(max) * 0.05, 0.1);
  // Padding never crosses zero: a loop time or a current that is never negative gets no
  // negative axis.
  return [min >= 0 && max > 0 ? Math.max(0, min - padding) : min - padding,
    max <= 0 && min < 0 ? Math.min(0, max + padding) : max + padding];
}

// When comparing, where each run is lined up: the op-mode start event, the first time the robot
// moves more than `thresholdIn` from where it began, or the log's first record. Falls back to 0.
export function alignmentAnchor(events = [], poses = [], mode, thresholdIn = 1) {
  if (mode === 'start') return events.find(event => event.text === 'start')?.tSec ?? 0;
  if (mode !== 'motion') return 0;
  let origin = null;
  for (const [time, pose] of poses) {
    if (!Array.isArray(pose) || !finite(pose[0]) || !finite(pose[1])) continue;
    if (!origin) origin = pose;
    else if (Math.hypot(pose[0] - origin[0], pose[1] - origin[1]) > thresholdIn) return time;
  }
  return 0;
}

export const shiftSeries = (series = [], offset) => offset ? series.map(([time, value]) => [time + offset, value]) : series;

// The next problem starting after `time`, or the last one starting before it. Problems are sorted.
export function adjacentProblem(problems, time, direction) {
  const epsilon = 1e-6;
  return (direction > 0 ? problems.find(item => item.startSec > time + epsilon)
    : problems.findLast(item => item.startSec < time - epsilon)) ?? null;
}

// Problems under the cursor: spans that cover it, and point problems within `nearSec` of it.
export function problemsAt(problems, time, nearSec = 0.1) {
  return problems.filter(item => item.endSec > item.startSec
    ? item.startSec <= time && time <= item.endSec
    : Math.abs(item.startSec - time) <= nearSec);
}

export const buttonNames = ['Cross', 'Circle', 'Square', 'Triangle', 'L1', 'R1', 'Up', 'Down', 'Left', 'Right', 'Options', 'Create', 'L3', 'R3', 'Touchpad'];

export function discreteOptions(channels) {
  const commandSource = ['commands/active', 'commands/running'].find(name => channels.some(channel => channel.name === name));
  const options = [{key: '@commands', name: 'Commands', source: commandSource, label: 'Commands', componentLabel: null, unit: 'state', note: 'Commands running'}];
  for (const channel of channels) {
    if (!['string', 'boolean', 'int64'].includes(channel.type) || ['events', 'commands/events', 'commands/active', 'commands/running'].includes(channel.name)) continue;
    const base = {key: channel.name, name: channel.name, source: channel.name, label: channel.name, componentLabel: null, unit: channel.type === 'boolean' ? 'on/off' : 'state',
      note: CHANNEL_NOTES[channel.name] ?? '', constant: Boolean(channel.constant)};
    options.push(base);
    if (/^gamepad[12]\/buttons$/.test(channel.name)) {
      buttonNames.forEach((label, bit) => options.push({...base, key: `${channel.name}::${bit}`, label: `${channel.name} / ${label}`, componentLabel: label, bit, unit: 'on/off'}));
    }
  }
  return options;
}

export function discreteSeries(series, bit) {
  return series.map(([time, value]) => [time, bit !== undefined
    ? (finite(value) ? Boolean(value & (1 << bit)) : null)
    : (typeof value === 'string' || typeof value === 'boolean' || finite(value) ? value : null)]);
}

// Spans per command name from the sampled active set, for logs without lifecycle records. A name
// is active while it appears in consecutive samples; sampling makes the edges approximate.
export function activeCommandSpans(series = [], endSec) {
  const open = new Map(), spans = [];
  const names = value => new Set(typeof value === 'string' && value ? value.split('\n').map(line => line.replace(/^#\d+ /, '').replace(/ \(suspended\)$/, '')).filter(Boolean) : []);
  for (const [time, value] of series) {
    const active = names(value);
    for (const [name, start] of [...open]) {
      if (!active.has(name)) { spans.push({name, startSec: start, endSec: time, outcome: 'SAMPLED'}); open.delete(name); }
    }
    for (const name of active) if (!open.has(name)) open.set(name, time);
  }
  for (const [name, start] of open) spans.push({name, startSec: start, endSec, outcome: 'SAMPLED'});
  return spans.sort((a, b) => a.startSec - b.startSec);
}

export function discreteIntervals(series, end) {
  const changes = [];
  for (const [time, value] of series) {
    if (changes.at(-1)?.[0] === time) changes.pop();
    if (!changes.length || changes.at(-1)[1] !== value) changes.push([time, value]);
  }
  return changes.flatMap(([start, value], i) => {
    const stop = Math.min(changes[i + 1]?.[0] ?? end, end);
    return value !== null && start < stop ? [[start, {end: stop, value}]] : [];
  });
}

// Timeline ticks: labelled ones on round times from `origin` (the op-mode start), at least 64 px apart,
// with four unlabelled ones between.
export function timelineTicks(length, origin, width) {
  const step = [0.5, 1, 2, 5, 10, 20, 30, 60, 120, 300, 600].find(step => step / length * width >= 64) ?? 1800;
  const ticks = [];
  for (let i = Math.ceil(-origin / step * 5); origin + i * step / 5 <= length; i++) {
    ticks.push({tSec: origin + i * step / 5, label: i % 5 ? null : `${i < 0 ? '−' : ''}${Math.abs(i / 5 * step)}`});
  }
  return ticks;
}

export const minutes = seconds => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;

// Each time the robot passed within `radiusIn` of `point`, as {startSec, endSec, atSec}, where
// atSec is that pass's closest sample.
export function posePasses(series, point, radiusIn) {
  const passes = [];
  let current = null;
  for (const [time, pose] of series) {
    const distance = Array.isArray(pose) && finite(pose[0]) && finite(pose[1]) ? Math.hypot(pose[0] - point[0], pose[1] - point[1]) : Infinity;
    if (distance <= radiusIn) {
      if (!current) { current = {startSec: time, endSec: time, atSec: time, distance}; passes.push(current); }
      current.endSec = time;
      if (distance < current.distance) { current.distance = distance; current.atSec = time; }
    } else current = null;
  }
  return passes.map(({startSec, endSec, atSec}) => ({startSec, endSec, atSec}));
}

// The pass to jump to from `time`: the first one starting after it, wrapping to the first.
export function nextPass(passes, time) {
  return passes.find(pass => pass.startSec > time + 1e-6) ?? passes[0] ?? null;
}

// The graph window while following playback: `length` seconds with the cursor `lead` of the way
// across, so more of the past shows than of what is coming, clamped to the run. A length longer
// than the run, including Infinity for "All", shows the whole run.
export function followWindow(time, length, end, lead = 2 / 3) {
  const runEnd = Math.max(end, 0.001), span = Math.min(length, runEnd);
  const start = Math.max(0, Math.min(runEnd - span, time - span * lead));
  return [start, start + span];
}

// ShooterConfig.atSpeedRpm and TurretConfig.onTargetDeg: inside these, a shot only waits for it to stay there.
const AT_SPEED_RPM = 75, ON_TARGET_DEG = 2;

// What a waiting shot still needs (Transfer/waitingOn or skipping), with the number behind it at the playhead.
export function waitReasons(waitingOn, {rpm, targetRpm, offAimDeg} = {}) {
  const spinning = finite(rpm) && targetRpm > 0, off = Math.abs(offAimDeg ?? NaN);
  return (waitingOn || '').split(', ').filter(Boolean).map((reason, _, all) => {
    if (reason.startsWith('flywheel')) return !spinning ? reason : Math.abs(rpm - targetRpm) <= AT_SPEED_RPM ? 'flywheel settling'
      : `${reason} ${Math.round(rpm)}/${Math.round(targetRpm)} rpm`;
    if (reason !== 'turret') return reason;
    if (!finite(off)) return all.includes('no goal') ? '' : 'turret not on target';
    return off <= ON_TARGET_DEG ? 'turret settling' : `turret ${off.toFixed(off < 10 ? 1 : 0)}° off`;
  }).filter(Boolean);
}

// The shot at the playhead: waiting (red), feeding although a normal shot wouldn't (orange), or feeding
// with everything ready (green). `skipping` stays empty from when a normal shot would have fed.
export function shotState({shot, waitingOn, skipping}, numbers) {
  if (!shot) return null;
  const forcedThrough = {kingshot: 'KINGSHOT', forced: 'FORCED AT TIME LIMIT'}[shot];
  if (skipping) {
    const label = shot !== 'kingshot' ? forcedThrough : waitingOn ? 'KINGSHOT WAITING' : 'KINGSHOT TRIGGERED';
    return {tone: 'skip', label, reasons: waitReasons(skipping, numbers)};
  }
  if (waitingOn) return {tone: 'wait', label: 'NOT FEEDING', reasons: waitReasons(waitingOn, numbers)};
  return forcedThrough ? {tone: 'go', label: forcedThrough, reasons: ['ready anyway']} : {tone: 'go', label: 'SHOOTING', reasons: []};
}

// How long before a normal shot the kingshot at `time` fed: {sec, final}, or null before it feeds. Until a
// normal shot would have fed (`skipping` empties before the shot ends) it is only the time so far.
export function kingshotSaved({shot = [], waitingOn = [], skipping = []}, time) {
  const index = indexAt(shot, time);
  if (shot[index]?.[1] !== 'kingshot') return null;
  const emptyFrom = (series, from) => sampleAt(series, from) ? series.find(([at, value]) => at > from && !value)?.[0] ?? Infinity : from;
  const fed = emptyFrom(waitingOn, shot[index][0]);
  if (fed > time) return null;
  const normal = emptyFrom(skipping, fed), final = normal <= time && normal < (shot[index + 1]?.[0] ?? Infinity);
  return {sec: (final ? normal : time) - fed, final};
}

// The HIVE tips the camera saw (hive.py: report.hiveTips), in time order. It only sees a tip while it
// looks at that HIVE, so a tip has a time only when both sides of it were seen within TIP_KNOWN_SEC.
const TIP_KNOWN_SEC = 1;
export function hiveTips(run) {
  const time = sec => (sec - (run.startSec ?? 0)).toFixed(1);
  return Object.entries(run.report.hiveTips ?? {}).flatMap(([alliance, tips]) => tips.map(tip => ({...tip, alliance,
    text: `${alliance} HIVE TIPPED: ${tip.side.toLowerCase()} CELL up${tip.tSec - tip.afterSec > TIP_KNOWN_SEC ? `, between ${time(tip.afterSec)} and ${time(tip.tSec)} s` : ''}`,
  }))).sort((a, b) => a.tSec - b.tSec);
}

// How often each HIVE the camera saw tipped, or null when it saw neither.
export function tipCount(run) {
  const seen = Object.entries(run.report.hiveTips ?? {});
  return seen.length ? {value: seen.map(([, tips]) => tips.length).join('–'), unit: seen.map(([alliance]) => alliance.toLowerCase()).join('–')} : null;
}

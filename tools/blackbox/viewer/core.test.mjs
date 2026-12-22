import test from 'node:test';
import assert from 'node:assert/strict';
import {activeCommandSpans, moveStart, servoTurretAngles, turretAim, TURRET_AXIS_FORWARD_IN, LIMELIGHT_FORWARD_OF_AXIS_IN, LIMELIGHT_PITCH_UP_DEG, tagSightings, fieldPoint, fieldView, sampleAt, plotPoints, plotBounds, plotMargins, extremes, scalarSeries, channelOptions, channelTree, discreteOptions, discreteSeries, discreteIntervals, alignmentAnchor, shiftSeries, adjacentProblem, problemsAt, timelineTicks, posePasses, nextPass, followWindow, matchChannels, splitChannels, eventShown, waitReasons, shotState, kingshotSaved, hiveTips, tipCount} from './core.mjs';
import {hiveStates} from './field-elements.js';
import {CHANNEL_NOTES} from './channel-notes.mjs';
import {readdirSync} from 'node:fs';
import {EMPTY_LABELS, assignRun, libraryDays, matchName, matchTitle, runType, suggestMatches} from './labels.mjs';
import {FLIGHT_SEC, LANDED_SEC, ballsAt, placeChips, runShots, shotDetail, shotLine, shotTotals, unknownBursts} from './shots.mjs';
import {sharedApi} from './shared.mjs';

test('Pedro field corners retain their axes with only screen Y inverted', () => {
  const view = {minX: 0, minY: 0, span: 141.5};
  assert.deepEqual(fieldPoint([0, 0, 0], view, 20, 10, 283), [20, 293]);
  assert.deepEqual(fieldPoint([141.5, 141.5, 0], view, 20, 10, 283), [303, 10]);
  const [x, y] = fieldPoint([8, 56, Math.PI / 2], view, 20, 10, 283);
  assert.ok(Math.abs(x - 36) < 1e-10 && Math.abs(y - 181) < 1e-10);
});

test('field view stays on the field when the whole robot does', () => {
  const view = fieldView([[0, [8, 56, 0]], [1, [133.5, 8, 0]], [2, [NaN, 900, 0]]], 141.5);
  assert.deepEqual(view, {minX: 0, minY: 0, span: 141.5, tile: 141.5 / 6, tiles: 6});
  assert.deepEqual(fieldView([], 141.5).tiles, 6);
});

test('field view grows only once the centre of the robot is past a wall', () => {
  for (const pose of [[2, 72, 0], [8, 72, Math.PI / 4], [72, 140, NaN], [-0.4, 72, 0]]) {
    assert.deepEqual(fieldView([[0, pose]], 144), {minX: 0, minY: 0, span: 144, tile: 24, tiles: 6});
  }
  assert.equal(fieldView([[0, [-0.6, 72, 0]]], 144).minX, -24);
  assert.equal(fieldView([[0, [-20, 72, 0]]], 144).minX, -48);
});

test('field view grows by whole tiles to hold an off-field path and stays square', () => {
  const tile = 144 / 6;
  const view = fieldView([[0, [10, 10, 0]], [1, [-30, 10, 0]], [2, [20, 160, 0]]], 144);
  assert.equal(view.minX, -2 * tile);
  assert.ok(view.minY <= 0 && view.minY + view.span >= 168);
  assert.equal(view.span, view.tiles * tile);
});

test('field view keeps the farthest real pose and caps growth at one field per side', () => {
  const tile = 144 / 6;
  assert.equal(fieldView([[0, [72, -103, 0]]], 144).minY, -5 * tile);
  const far = fieldView([[0, [-1000, 72, 0]], [1, [1000, 72, 0]]], 144);
  assert.deepEqual([far.minX, far.span], [-144, 432]);
});

test('cursor uses latest known state, never a future sample or interpolated command', () => {
  const series = [[1.000001, 'START'], [1.000002, 'FINISH'], [2, null]];
  assert.equal(sampleAt(series, 1), null);
  assert.equal(sampleAt(series, 1.000001), 'START');
  assert.equal(sampleAt(series, 1.000002), 'FINISH');
  assert.equal(sampleAt(series, 1.5), 'FINISH');
  assert.equal(sampleAt(series, 2.5), null);
});

test('plot reduction preserves short spikes, troughs, and invalid-data gaps', () => {
  const series = Array.from({length: 10000}, (_, i) => [i / 100, 0]);
  series[3333][1] = 100;
  series[3334][1] = -80;
  series[3335][1] = null;
  const points = plotPoints(series, 0, 100, 100);
  assert.ok(points.some(([t, v]) => t === 33.33 && v === 100));
  assert.ok(points.some(([t, v]) => t === 33.34 && v === -80));
  assert.ok(points.some(([t, v]) => t === 33.35 && v === null));
  assert.ok(points.length < 500);
});

test('unit scales past two widen the graph margins alternately left and right', () => {
  assert.deepEqual(plotMargins(0), [45, 45]);
  assert.deepEqual(plotMargins(2), [45, 45]);
  assert.deepEqual(plotMargins(3), [87, 45]);
  assert.deepEqual(plotMargins(4), [87, 87]);
  assert.deepEqual(plotMargins(5), [129, 87]);
});

test('plots retain neighboring samples at zoom boundaries', () => {
  assert.deepEqual(plotPoints([[0, 1], [1, 2], [2, 3], [3, 4]], 1.2, 1.8), [[1, 2], [2, 3]]);
});

test('overlays share bounds per unit while ignoring hidden layers and future values', () => {
  const layers = [
    {axis: 0, visible: true, points: [[0, 10], [1, 12], [3, 900]]},
    {axis: 0, visible: true, points: [[0, 8], [1, null]]},
    {axis: 0, visible: false, points: [[0, -1000]]},
    {axis: 1, visible: true, points: [[0, 100], [1, 200]]},
  ];
  assert.deepEqual(plotBounds(layers, 0, 2), [7.52, 12.48]);
  assert.deepEqual(plotBounds(layers, 1, 2), [88, 212]);
  const [min, max] = plotBounds([{axis: 0, visible: true, points: [[0, 0]]}], 0, 1);
  assert.ok(min < 0 && max > 0);
  assert.ok(plotBounds([], 0, 1).every(Number.isFinite));
});

test('native heading stays radians and loop graphs explicitly convert ns to ms', () => {
  const options = channelOptions([{name: 'pose', type: 'double[]', components: 3},
    {name: 'loop/totalNanos', type: 'int64'}, {name: 'events', type: 'string'}]);
  assert.equal(options.length, 4);
  assert.equal(options[2].unit, 'rad');
  assert.equal(options[2].scale, 1);
  assert.equal(options[3].unit, 'ms');
  assert.deepEqual(scalarSeries([[0, 12000000]], null, options[3].scale), [[0, 12]]);
  assert.deepEqual(scalarSeries([[0, [3, null, NaN]]], 1), [[0, null]]);
});

test('extremes cover only the window, skip gaps, and keep the earliest tie', () => {
  const series = [[0, 99], [1, 2], [2, null], [3, 7], [4, -1], [5, 7], [6, -50]];
  assert.deepEqual(extremes(series, 0.5, 5.5), {min: [4, -1], max: [3, 7]});
  assert.equal(extremes(series, 2, 2.5), null);
  assert.equal(extremes([], 0, 1), null);
});

test('velocity gets a derived speed channel in in/s', () => {
  const options = channelOptions([{name: 'velocity', type: 'double[]', components: 3}]);
  const speed = options.find(option => option.key === 'velocity::speed');
  assert.equal(speed.label, 'velocity / Speed');
  assert.equal(speed.unit, 'in/s');
  assert.deepEqual(scalarSeries([[0, [3, -4, 1]], [1, [3, null, 0]]], speed.component), [[0, 5], [1, null]]);
});

test('drive wheel arrays are labelled by wheel, velocity in ticks/s', () => {
  const options = channelOptions([
    {name: 'Drive/motors/power', type: 'double[]', components: 4},
    {name: 'Drive/motors/velocityTps', type: 'double[]', components: 4},
  ]);
  assert.deepEqual(options.slice(0, 4).map(option => option.componentLabel), ['leftFront', 'rightFront', 'leftRear', 'rightRear']);
  assert.equal(options[0].unit, '');
  assert.equal(options[5].label, 'Drive/motors/velocityTps / rightFront');
  assert.equal(options[5].unit, 'ticks/s');
});

test('traction channels read in in/s, turn in rad/s', () => {
  const options = channelOptions([
    {name: 'BlackBox/traction/wheels', type: 'double[]', components: 3},
    {name: 'BlackBox/traction/mismatchInPerS', type: 'double'},
  ]);
  assert.deepEqual(options.slice(0, 3).map(option => [option.componentLabel, option.unit]),
    [['Forward', 'in/s'], ['Left', 'in/s'], ['Turn', 'rad/s']]);
  assert.equal(options.find(option => option.name === 'BlackBox/traction/mismatchInPerS').unit, 'in/s');
});

test('battery and hub channels read in volts and amps', () => {
  const options = channelOptions([
    {name: 'BlackBox/battery/restingVolts', type: 'double'},
    {name: 'BlackBox/battery/currentAmps', type: 'double'},
    {name: 'hubs/control/volts', type: 'double'},
    {name: 'hubs/control/currentAmps', type: 'double'},
  ]);
  assert.deepEqual(options.map(option => option.unit), ['V', 'A', 'V', 'A']);
});

test('channel folders retain complete paths, array components, and prefix collisions', () => {
  const options = channelOptions([
    {name: 'Drive/motors/leftFront/power', type: 'double'},
    {name: 'Drive/motors/rightFront/power', type: 'double'},
    {name: 'Drive/motors', type: 'double'},
    {name: 'pose', type: 'double[]', components: 3},
    {name: 'battery', type: 'double'},
  ]);
  const tree = channelTree(options);
  const motors = tree.children.get('Drive').children.get('motors');
  assert.equal(motors.options[0].key, 'Drive/motors::');
  assert.equal(motors.children.get('leftFront').children.get('power').options[0].key, 'Drive/motors/leftFront/power::');
  assert.equal(motors.children.get('rightFront').children.get('power').options[0].key, 'Drive/motors/rightFront/power::');
  assert.equal(tree.children.get('pose').children.get('Heading').options[0].key, 'pose::2');
  assert.equal(tree.children.get('battery').options[0].unit, 'V');
});

test('discrete states preserve transitions, gaps, false, and simultaneous timestamp updates', () => {
  const series = [[1, 'intake'], [2, 'intake'], [2, 'shoot'], [3, 'shoot'], [4, null], [5, false], [6, '']];
  assert.deepEqual(discreteIntervals(series, 7), [
    [1, {end: 2, value: 'intake'}], [2, {end: 4, value: 'shoot'}],
    [5, {end: 6, value: false}], [6, {end: 7, value: ''}],
  ]);
  assert.equal(sampleAt(series, .5), null);
  assert.equal(sampleAt(series, 2), 'shoot');
  assert.deepEqual(discreteIntervals([[1, 'A'], [2, 'B'], [2, 'A'], [3, 'C']], 2.5), [[1, {end: 2.5, value: 'A'}]]);
  assert.deepEqual(discreteIntervals([[1.000001, 'A'], [1.000002, 'B']], 2)[0], [1.000001, {end: 1.000002, value: 'A'}]);
});

test('discrete picker includes command state and individual gamepad buttons, not held event messages', () => {
  const options = discreteOptions([
    {name: 'commands/active', type: 'string'}, {name: 'commands/running', type: 'string'},
    {name: 'commands/events', type: 'string'}, {name: 'events', type: 'string'},
    {name: 'driveMode', type: 'string'}, {name: 'gamepad1/buttons', type: 'int64'},
  ]);
  assert.equal(options[0].key, '@commands');
  assert.equal(options[0].source, 'commands/active');
  assert.equal(options.filter(option => option.name === 'events' || option.name === 'commands/events').length, 0);
  const button = options.find(option => option.key === 'gamepad1/buttons::1');
  assert.equal(button.componentLabel, 'Circle');
  assert.deepEqual(discreteSeries([[0, 0], [1, 3], [2, null]], button.bit), [[0, false], [1, true], [2, null]]);
  assert.deepEqual(discreteSeries([[0, ''], [1, false], [2, NaN]]), [[0, ''], [1, false], [2, null]]);
  assert.equal(discreteOptions([{name: 'commands/running', type: 'string'}])[0].source, 'commands/running');
  assert.equal(discreteOptions([])[0].source, undefined);
});

test('moving the start pose carries the whole path rigidly with it', () => {
  const close = (a, b) => a.every((v, i) => Math.abs(v - b[i]) < 1e-9);
  const poses = [[0, [10, 10, 0]], [1, [20, 10, 0]], [2, [20, 20, Math.PI / 2, 7]]];
  const moved = moveStart(poses, [50, 60, Math.PI / 2]);
  assert.ok(close(moved[0][1], [50, 60, Math.PI / 2]));
  assert.ok(close(moved[1][1], [50, 70, Math.PI / 2]), 'forward stays forward');
  assert.ok(close(moved[2][1], [40, 70, Math.PI, 7]), 'turns and extra fields carry over');
  assert.equal(moved[1][0], 1);
  assert.equal(moveStart(poses, [10, 10, 0]), poses);
  assert.deepEqual(moveStart([], [1, 2, 3]), []);
});

test('turret angle follows the commanded servo position through the servo lag and slew', () => {
  const position = deg => 0.4 + deg / 600;
  const playback = {
    'Turret/servoPosition': Array.from({length: 51}, (_, i) => [i * 0.01, position(i < 10 ? 0 : 90)]),
    'Turret/config/forwardPosition': [[0, 0.4]], 'Turret/config/degPerPosition': [[0, 600]],
    'Turret/config/servoLagMs': [[0, 100]], 'Turret/config/maxTurretDegPerS': [[0, 450]],
  };
  const angles = servoTurretAngles(playback), at = t => sampleAt(angles, t + 1e-9);
  const close = (a, b) => Math.abs(a - b) < 1e-6;
  assert.ok(close(at(0.19), 0), 'still before the lag has passed');
  assert.ok(close(at(0.25), 450 * 0.05), 'turning at the slew rate');
  assert.ok(close(at(0.5), 90), 'arrived');
  assert.deepEqual(servoTurretAngles({}), []);
});

test('turret aim turns the logged robot-relative angles into field bearings from the turret axis', () => {
  const playback = {'Turret/angleDeg': [[1, 30]], 'Turret/targetDeg': [[1, 35]],
    'Turret/goalAngleDeg': [[1, NaN], [2, 90]], 'Turret/goalDistanceIn': [[1, NaN], [2, 50]]};
  const close = (a, b) => Math.abs(a - b) < 1e-9;
  const aim = turretAim([10, 20, Math.PI / 2], playback, 1.5);
  assert.ok(close(aim.origin[0], 10) && close(aim.origin[1], 20 + TURRET_AXIS_FORWARD_IN));
  assert.ok(close(aim.cameraBearing, Math.PI / 2 + Math.PI / 6));
  assert.equal(aim.targetDeg, 35);
  assert.equal(aim.goalBearing, null);
  assert.equal(aim.goalPoint, null);
  const locked = turretAim([0, 0, 0], playback, 2);
  assert.ok(close(locked.goalBearing, Math.PI / 2));
  assert.ok(close(locked.goalPoint[0], TURRET_AXIS_FORWARD_IN) && close(locked.goalPoint[1], 50));
  assert.equal(turretAim([0, 0, 0], {}, 1), null);
  assert.equal(turretAim([0, NaN, 0], playback, 1), null);
});

test('with the encoder logged, the turret is drawn at its measured angle, not the servo model', () => {
  const playback = {'Turret/servoAngleDeg': [[1, -93]], 'Turret/angleDeg': [[1, -87.5]], 'Turret/measuredDeg': [[0, NaN], [1, -87.5]]};
  assert.equal(turretAim([0, 0, 0], playback, 1).angleDeg, -87.5);
  assert.equal(turretAim([0, 0, 0], {...playback, 'Turret/measuredDeg': [[1, NaN]]}, 1).angleDeg, -93);
});

test('tags are placed from where the robot and turret were when the image was taken', () => {
  const close = (a, b) => Math.abs(a - b) < 1e-9;
  const pitch = LIMELIGHT_PITCH_UP_DEG * Math.PI / 180;
  const playback = {
    pose: [[0.9, [0, 0, 0]], [1, [5, 0, 0]]], 'Turret/angleDeg': [[0.9, 90], [1, 0]],
    'Limelight/frameAgeMs': [[1, 100]],
    'Limelight/tags/id': [[1, [40, 41]]], 'Limelight/tags/txDegrees': [[1, [0, 10]]],
    'Limelight/tags/xInches': [[1, [0, NaN]]], 'Limelight/tags/yInches': [[1, [0, NaN]]], 'Limelight/tags/zInches': [[1, [30, NaN]]],
  };
  const [placed, direction] = tagSightings(playback, 1);
  const ahead = 30 * Math.cos(pitch) + LIMELIGHT_FORWARD_OF_AXIS_IN;
  assert.equal(placed.id, 40);
  assert.ok(close(placed.origin[0], TURRET_AXIS_FORWARD_IN) && close(placed.origin[1], 0));
  assert.ok(close(placed.point[0], TURRET_AXIS_FORWARD_IN) && close(placed.point[1], ahead));
  assert.equal(direction.id, 41);
  assert.equal(direction.point, null);
  assert.ok(close(direction.bearing, Math.PI / 2 - 10 * Math.PI / 180));
  assert.deepEqual(tagSightings({...playback, 'Limelight/tags/id': [[1, []]]}, 1), []);
  assert.deepEqual(tagSightings({}, 1), []);
});

test('sampled active sets become one span per command name', () => {
  const series = [[0, ''], [1, '#1 Drive teleop'], [2, '#1 Drive teleop\n#2 Ball aim (suspended)'], [3, '#2 Ball aim'], [4, '']];
  assert.deepEqual(activeCommandSpans(series, 6), [
    {name: 'Drive teleop', startSec: 1, endSec: 3, outcome: 'SAMPLED'},
    {name: 'Ball aim', startSec: 2, endSec: 4, outcome: 'SAMPLED'},
  ]);
  assert.deepEqual(activeCommandSpans([[0, '#1 Held']], 9), [{name: 'Held', startSec: 0, endSec: 9, outcome: 'SAMPLED'}]);
  assert.deepEqual(activeCommandSpans(), []);
});

test('graph padding never invents a negative loop time', () => {
  assert.deepEqual(plotBounds([{axis: 0, visible: true, points: [[0, 0], [1, 50]]}], 0, 1), [0, 56]);
  assert.deepEqual(plotBounds([{axis: 0, visible: true, points: [[0, -50], [1, 0]]}], 0, 1), [-56, 0]);
});

test('compared runs line up at op-mode start, first movement, or log start', () => {
  const events = [{tSec: 0.4, text: 'init X'}, {tSec: 1.2, text: 'start'}];
  const poses = [[0.5, [NaN, 0, 0]], [1, [10, 10, 0]], [2, [10.5, 10, 0]], [3, [12, 10, 0]]];
  assert.equal(alignmentAnchor(events, poses, 'start'), 1.2);
  assert.equal(alignmentAnchor([], poses, 'start'), 0);
  assert.equal(alignmentAnchor(events, poses, 'motion'), 3);
  assert.equal(alignmentAnchor(events, poses, 'log'), 0);
  assert.deepEqual(shiftSeries([[1, 'a'], [2, 'b']], 0.5), [[1.5, 'a'], [2.5, 'b']]);
});

test('problem stepping and the problems under the cursor', () => {
  const problems = [{startSec: 2, endSec: 4}, {startSec: 6, endSec: 6}, {startSec: 9, endSec: 9.5}];
  assert.equal(adjacentProblem(problems, 0, 1), problems[0]);
  assert.equal(adjacentProblem(problems, 2, 1), problems[1]);
  assert.equal(adjacentProblem(problems, 6, -1), problems[0]);
  assert.equal(adjacentProblem(problems, 2, -1), null);
  assert.deepEqual(problemsAt(problems, 3), [problems[0]]);
  assert.deepEqual(problemsAt(problems, 6.05), [problems[1]]);
  assert.deepEqual(problemsAt(problems, 5), []);
});

test('clicking the field finds every pass near the point and cycles through them', () => {
  const series = [[0, [0, 0, 0]], [1, [10, 0, 0]], [2, [11, 0, 0]], [3, [30, 0, 0]], [4, [10.5, 0.2, 0]], [5, [NaN, 0, 0]], [6, [9, 0, 0]]];
  const passes = posePasses(series, [10.4, 0], 2);
  assert.deepEqual(passes, [{startSec: 1, endSec: 2, atSec: 1}, {startSec: 4, endSec: 4, atSec: 4}, {startSec: 6, endSec: 6, atSec: 6}]);
  assert.equal(nextPass(passes, 0), passes[0]);
  assert.equal(nextPass(passes, 1), passes[1]);
  assert.equal(nextPass(passes, 6), passes[0]);
  assert.equal(nextPass([], 0), null);
});

test('a following graph window keeps its length and the cursor two thirds across, within the run', () => {
  assert.deepEqual(followWindow(100, 9, 300), [94, 103]);
  assert.deepEqual(followWindow(2, 9, 300), [0, 9]);
  assert.deepEqual(followWindow(299, 9, 300), [291, 300]);
  assert.deepEqual(followWindow(5, 9, 6), [0, 6]);
  assert.deepEqual(followWindow(150, Infinity, 300), [0, 300]);
  assert.deepEqual(followWindow(0, 10, 0), [0, 0.001]);
});

test('timeline ticks land on round times from the op-mode start', () => {
  const ticks = timelineTicks(12, 2.5, 600), labelled = ticks.filter(tick => tick.label !== null);
  assert.deepEqual(labelled.map(tick => [tick.tSec, tick.label]), [[0.5, '−2'], [2.5, '0'], [4.5, '2'], [6.5, '4'], [8.5, '6'], [10.5, '8']]);
  assert.ok(ticks.every(tick => tick.tSec >= 0 && tick.tSec <= 12));
  assert.ok(timelineTicks(7200, 0, 300).length < 100);
});

const matchChannelList = [
  {name: 'Turret/goalAngleDeg', type: 'double'}, {name: 'Turret/measuredDeg', type: 'double'},
  {name: 'Turret/config/leadMs', type: 'double'}, {name: 'Turret/loop/periodicNanos', type: 'int64'},
  {name: 'loop/totalNanos', type: 'int64'}, {name: 'loop/hz', type: 'double'}, {name: 'loop/windowMax/recordNanos', type: 'int64'},
  {name: 'Intake/velocityTps', type: 'double', constant: true}, {name: 'Turret/encoderFault', type: 'boolean', constant: true},
  {name: 'Turret/onTarget', type: 'boolean'},
];

test('loop timings, settings and channels that never changed are set apart, in both pickers', () => {
  const signals = splitChannels(channelOptions(matchChannelList));
  assert.deepEqual(signals.common.map(option => option.name), ['Turret/goalAngleDeg', 'Turret/measuredDeg', 'loop/totalNanos', 'loop/hz', 'Turret/onTarget']);
  assert.deepEqual(signals.rare.map(option => option.name), ['Turret/config/leadMs', 'Turret/loop/periodicNanos', 'loop/windowMax/recordNanos', 'Intake/velocityTps', 'Turret/encoderFault']);
  const states = splitChannels(discreteOptions(matchChannelList));
  assert.ok(states.common.some(option => option.name === 'Turret/onTarget') && states.common.some(option => option.key === '@commands'));
  assert.ok(states.rare.some(option => option.name === 'Turret/encoderFault'));
});

test('channel search reads the plain descriptions as well as the names, rarely needed channels included', () => {
  const options = channelOptions(matchChannelList);
  const names = query => matchChannels(options, query).map(option => option.name);
  assert.equal(names('where the goal is')[0], 'Turret/goalAngleDeg');
  assert.equal(names('where is the goal')[0], 'Turret/goalAngleDeg');
  assert.deepEqual(names('turret measured'), ['Turret/measuredDeg']);
  assert.deepEqual(names('leadms'), ['Turret/config/leadMs']);
  assert.deepEqual(names('no such channel'), []);
});

test('every array component carries its channel description, and loop/hz reads in Hz', () => {
  const options = channelOptions([{name: 'velocity', type: 'double[]', components: 3}, {name: 'loop/hz', type: 'double'}]);
  assert.ok(options.slice(0, 3).every(option => option.note === CHANNEL_NOTES.velocity));
  assert.equal(options.at(-1).unit, 'Hz');
  assert.equal(channelOptions([{name: 'Some/newChannel', type: 'double'}])[0].note, '');
});

test('the shots filter keeps shot lines and marks, not the burst commands or other events', () => {
  const texts = ['start', 'BURST 12 distance=44.2 waited=1.9s (turret 1.6s)', 'BURST 13 cancelled after 0.6s (turret 0.6s)', 'MADE 12 distance=44.2',
    'HIGH 12 distance=44.2', 'LOW 12 distance=44.2', 'START #7 Burst', 'LOOP OVERRUN: 110 ms'];
  assert.deepEqual(texts.filter(text => eventShown('shots', text)), texts.slice(1, 6));
  assert.deepEqual(texts.filter(text => eventShown('faults', text)), ['LOOP OVERRUN: 110 ms']);
  assert.equal(texts.filter(text => eventShown('all', text)).length, texts.length);
});

// The Dec 20 competition: name, driven from (null: never left init) and log end, seconds.
const DEC_20 = [
  ['FlowerTestTeleOp-20261220-085056-387-1', 1, 500], ['BlueAutoNoFlower-20261220-111649-417-1', 2.38, 5.82],
  ['BlueAutoNoFlower-20261220-112413-953-1', null, 12.46], ['BlueAutoNoFlower-20261220-112620-813-1', 186.72, 211.65],
  ['BlueTeleOp-20261220-113002-690-1', 3.13, 124.06], ['RedTeleOp-20261220-114446-501-1', 1.43, 91.1],
  ['RedAutoNoFlower-20261220-120744-509-1', null, 4.04], ['RedAutoNoFlower-20261220-120822-914-1', null, 10.08],
  ['RedAutoNoFlower-20261220-120903-057-1', 292.44, 313.89], ['RedTeleOp-20261220-121431-623-1', 1.52, 40.95],
  ['RedTeleOp-20261220-121624-639-1', 1.11, 10.8], ['RedTeleOp-20261220-124634-487-1', 1.56, 20.37],
  ['RedTeleOp-20261220-125719-728-1', 1.55, 71.09], ['RedTeleOp-20261220-132354-332-1', 1.34, 546.67],
  ['RedAutoNoFlower-20261220-134706-521-1', 131.13, 151.87], ['RedTeleOp-20261220-134955-985-1', 1.01, 114.97],
  ['RedTeleOp-20261220-150823-849-1', 0.63, 7.41], ['RedTeleOp-20261220-150834-035-1', 0.62, 217.15],
  ['SimpleFarPreshootAuto-20261220-155136-490-1', 30.55, 43.68], ['RedTeleOp-20261220-155245-314-1', 0.96, 118.46],
  ['RedTeleOp-20261220-160020-182-1', 1.23, 9.29],
].map(([name, start, endSec]) => ({id: name, name: `${name}.wpilog`, scanned: true, uploaded: false, endSec, short: start === null || endSec - start < 5})).reverse();
const labelled = (changes = {}) => ({...structuredClone(EMPTY_LABELS), competitions: ['2026-12-20'], ...changes});
const clocks = names => names.map(name => name.match(/-\d{8}-(\d{4})/)[1]);

test('a competition day suggests each auto with the teleops right after it', () => {
  assert.deepEqual(suggestMatches(DEC_20, labelled()).map(match => [match.name, match.alliance, match.day, ...clocks(match.runs)]), [
    ['Match 1', 'Blue', '2026-12-20', '1126', '1130'], ['Match 2', 'Red', '2026-12-20', '1209', '1214', '1216'],
    ['Match 3', 'Red', '2026-12-20', '1347', '1349'], ['Match 4', 'Red', '2026-12-20', '1551', '1552']]);
  assert.deepEqual(suggestMatches(DEC_20, EMPTY_LABELS), []);
});

test('saved matches and hand-set runs are not suggested again, and the rest are named in time order', () => {
  const [first, second, third, fourth] = suggestMatches(DEC_20, labelled());
  const left = suggestMatches(DEC_20, labelled({matches: [second], types: {[third.runs[0]]: 'practice'}}));
  assert.deepEqual(left.map(match => [match.name, match.runs]), [['Match 1', first.runs], ['Match 3', fourth.runs]]);
  const renamed = [{...third, name: 'Playoff 3'}, {...first, name: 'Qual 2'}];
  assert.deepEqual(suggestMatches(DEC_20, labelled({matches: renamed})).map(match => match.name), ['Match 2', 'Match 4']);
  assert.equal(matchName(renamed, 'RedTeleOp-20261220-114446-501-1.wpilog'), 'Match 2');
  assert.equal(matchName([first, {...third, name: 'Match 2'}], 'RedTeleOp-20261220-114446-501-1.wpilog'), 'Match 3');
  assert.equal(matchName(renamed, 'RedTeleOp-20261221-114446-501-1.wpilog'), 'Match 1');
});

test('nothing is suggested while a run of that day is still being measured', () => {
  assert.deepEqual(suggestMatches(DEC_20.map((log, i) => i ? log : {...log, scanned: false}), labelled()), []);
});

test('a teleop more than two minutes after the auto, and diagnostics, are not a match', () => {
  const log = (name, endSec) => ({id: name, name: `${name}.wpilog`, scanned: true, uploaded: false, endSec, short: false});
  const suggested = (...logs) => suggestMatches(logs, labelled()).length;
  assert.equal(suggested(log('RedAuto-20261220-120000-000-1', 30), log('RedTeleOp-20261220-120230-000-1', 90)), 1);
  assert.equal(suggested(log('RedAuto-20261220-120000-000-1', 30), log('RedTeleOp-20261220-120231-000-1', 90)), 0);
  assert.equal(suggested(log('RedAuto-20261220-120000-000-1', 30), log('ShotTuningTeleOp-20261220-120100-000-1', 90)), 0);
});

test('every diagnostic op-mode defaults to Test and every other one to Practice', () => {
  const folder = new URL('../../../TeamCode/src/main/kotlin/org/firstinspires/ftc/teamcode/opmodes/', import.meta.url);
  const type = file => runType({name: `${file.replace('.kt', '')}-20261220-120000-000-1.wpilog`}, EMPTY_LABELS);
  for (const file of readdirSync(new URL('diagnostics/', folder))) assert.equal(type(file), 'test', file);
  for (const file of readdirSync(folder).filter(name => /(TeleOp|Auto)\.kt$/.test(name))) assert.equal(type(file), 'practice', file);
});

test('assigning a run moves it, and a match left without runs goes away', () => {
  const [match] = suggestMatches(DEC_20, labelled()), labels = labelled({matches: [match]});
  const [auto, teleop] = match.runs, extra = 'RedTeleOp-20261220-114446-501-1.wpilog';
  assignRun(labels, extra, match);
  assert.equal(runType({name: extra}, labels), 'match');
  assignRun(labels, extra, 'test');
  assert.deepEqual([match.runs, labels.types], [[auto, teleop], {[extra]: 'test'}]);
  assignRun(labels, auto, 'practice');
  assignRun(labels, teleop, 'practice');
  assert.deepEqual(labels.matches, []);
});

test('a match is titled by its name and alliance', () => {
  assert.equal(matchTitle({name: 'Qual 9', alliance: 'Red'}), 'Qual 9 · Red');
  assert.equal(matchTitle({name: 'Playoff 3', alliance: ''}), 'Playoff 3');
});

test('the library filters by type, name and note, and keeps the short runs of a match', () => {
  const match = {day: '2026-12-20', name: 'Qual 9', alliance: 'Red', note: 'died from ESD',
    runs: ['RedAutoNoFlower-20261220-120903-057-1.wpilog', 'RedTeleOp-20261220-121431-623-1.wpilog', 'RedAutoNoFlower-20261220-120744-509-1.wpilog']};
  const labels = labelled({competitions: [], matches: [match], types: {'RedTeleOp-20261220-160020-182-1.wpilog': 'test'}});
  const upload = {id: 'u', name: 'RedTeleOp-20261220-121431-623-1.wpilog', uploaded: true, scanned: true, short: false};
  const view = options => {
    const {days, hidden} = libraryDays([upload, ...DEC_20], labels, options);
    return {hidden, items: days.flatMap(day => day.items.map(item => item.match ? clocks(item.runs.map(log => log.name)) : `${item.log.uploaded ? 'imported ' : ''}${clocks([item.log.name])[0]}`))};
  };
  assert.deepEqual(view({type: 'match'}), {hidden: 0, items: [['1214', '1209', '1207']]});
  assert.deepEqual(view({type: 'test'}), {hidden: 0, items: ['1600', '0850']});
  for (const search of ['esd', 'qual 9']) assert.deepEqual(view({type: 'match', search}).items, [['1214', '1209', '1207']]);
  assert.deepEqual(view({type: 'match', search: 'teleop'}).items, [['1214']]);
  assert.deepEqual(view({type: 'practice', search: 'blue'}), {hidden: 2, items: ['1130', '1126']});
  assert.deepEqual(view({type: 'practice', search: 'blue', showShort: true}).items, ['1130', '1126', '1124', '1116']);
  assert.equal(view({}).items[0], 'imported 1214');
  assert.equal(view({}).items.filter(item => Array.isArray(item)).length, 1);
});

test('suggestions show under All and Matches, and stay plain runs under Practice', () => {
  const groups = type => libraryDays(DEC_20, labelled(), {type}).days.flatMap(day => day.items.filter(item => item.match).map(item => item.suggested));
  assert.deepEqual([groups('all'), groups('match'), groups('practice')], [[true, true, true, true], [true, true, true, true], []]);
});

const feed = (tSec, burst, rest = 'distance=41.2 rpm=2229 target=2147 hood=0.056 aimError=-3.39 source=camera') => ({tSec, text: `BURST ${burst} ${rest}`});
const ball = (result, note) => ({result, ...(note && {note})});
const shotRun = (events, shots = []) => ({shots, report: {events}});

test('a burst takes its balls from the video', () => {
  const event = feed(16, 7);
  const [shot] = runShots(shotRun([{tSec: 15, text: 'start'}, event], [{burst: 7, balls: [ball('made'), ball('made')]}]));
  assert.equal(shot.event, event);
  assert.deepEqual([shot.burst, shot.tSec, shot.distance, shot.rpm, shot.target, shot.aimError], [7, 16, 41.2, 2229, 2147, -3.39]);
  assert.deepEqual([shot.result, shot.label], ['made', '2/2']);
});

test('each ball leaves at its own time from the op-mode start, or with its burst when that is unknown', () => {
  const run = {...shotRun([feed(16, 7)], [{burst: 7, balls: [{result: 'made', leftSec: 6.2}, {result: 'missed', leftSec: 6.5}, ball('made')]}]), startSec: 10};
  assert.deepEqual(runShots(run)[0].balls.map(({leftSec}) => leftSec), [16.2, 16.5, 16]);
  const marked = runShots(shotRun([feed(16, 7), {tSec: 18, text: 'MADE 7 rpm=2186'}]));
  assert.equal(marked[0].balls[0].leftSec, 16);
});

test('a ball crosses to the CELL after it leaves, then stays a moment', () => {
  const shots = [{balls: [{result: 'made', leftSec: 10}, {result: 'missed', leftSec: 10.5}]}];
  const at = time => ballsAt(shots, time).map(({ball, fraction, landedSec}) => [ball.result, +fraction.toFixed(3), +landedSec.toFixed(3)]);
  assert.deepEqual(at(9.99), []);
  assert.deepEqual(at(10), [['made', 0, 0]]);
  assert.deepEqual(at(10 + FLIGHT_SEC / 2), [['made', 0.5, 0]]);
  assert.deepEqual(at(10.5 + FLIGHT_SEC), [['made', 1, 0.5], ['missed', 1, 0]]);
  assert.deepEqual(at(10.51 + FLIGHT_SEC + LANDED_SEC), []);
});

test('one miss makes a burst missed, and one unclear ball without a miss makes it unclear', () => {
  const results = (...balls) => { const [shot] = runShots(shotRun([feed(16, 7)], [{burst: 7, balls: balls.map(result => ball(result))}])); return [shot.result, shot.label]; };
  assert.deepEqual(results('made', 'unclear', 'missed'), ['missed', '1/3']);
  assert.deepEqual(results('made', 'made', 'unclear'), ['unclear', '2/3']);
});

test('an unmarked burst is unknown and an empty one fired nothing: neither is a miss', () => {
  const shots = runShots(shotRun([feed(16, 7), feed(17, 8)], [{burst: 8, balls: []}]));
  assert.deepEqual(shots.map(shot => [shot.result, shot.label, shot.balls.length]), [[null, 'not marked', 0], ['none', 'no ball', 0]]);
  assert.equal(shotTotals(shots), null);
});

test('only the line that starts a feed is a shot', () => {
  const lines = ['BURST 1 done: fed 0.8s, aim off up to 6.0°, rpm down to 2100', 'BURST 2 cancelled after 0.6s (turret 0.6s) presses=2', 'BURST 3 not fed: never ready to fire, waited=1.0s'];
  assert.deepEqual(runShots(shotRun(lines.map(text => ({tSec: 1, text})))), []);
});

test('the latest gamepad mark counts, and the video wins over it', () => {
  const mark = (tSec, what, burst) => ({tSec, text: `${what} ${burst} rpm=2186 target=2150 hood=0.000 distance=48.5 aimError=0.09`});
  const events = [feed(16, 1, 'rpm=2186 target=2150 hood=0.000 distance=48.5 range=48.3-48.9 aimError=0.09 inView=false'),
    mark(18, 'HIGH', 1), mark(19, 'MADE', 1), feed(26, 2), mark(28, 'LOW', 2), feed(36, 3), mark(38, 'MADE', 3)];
  const shots = runShots(shotRun(events, [{burst: 3, balls: [ball('missed')]}]));
  assert.deepEqual(shots.map(shot => [shot.result, shot.label]), [['made', 'in'], ['missed', 'low'], ['missed', '0/1']]);
  assert.equal(shots[0].distance, 48.5);
  assert.equal(shots[0].balls.length, 1);
});

test('totals count the video balls, or gamepad-marked bursts when there is no video', () => {
  const events = [feed(16, 1), feed(26, 2), {tSec: 28, text: 'HIGH 2 distance=40.0 rpm=2100'}, feed(36, 3)];
  assert.deepEqual(shotTotals(runShots(shotRun(events, [{burst: 1, balls: [ball('made'), ball('missed'), ball('unclear')]}]))),
    {made: 1, missed: 1, unclear: 1, total: 3, unmarked: 1, unit: 'balls'});
  assert.deepEqual(shotTotals(runShots(shotRun(events))), {made: 0, missed: 1, unclear: 0, total: 1, unmarked: 2, unit: 'bursts'});
});

test('a burst number the log does not have is reported, not dropped', () => {
  assert.deepEqual(unknownBursts(shotRun([feed(16, 7)], [{burst: 7, balls: []}, {burst: 99, balls: []}])), [99]);
});

test('a shot is a straight line along the turret angle, as long as the distance then or at the burst', () => {
  const end = goalDistanceIn => shotLine({distance: 40}, {origin: [50, 10], cameraBearing: Math.PI / 2, goalDistanceIn})[1].map(Math.round);
  assert.deepEqual([end(null), end(45)], [[50, 50], [50, 55]]);
  assert.deepEqual(shotLine({distance: 40}, {origin: [50, 10], cameraBearing: 0, goalDistanceIn: null})[0], [50, 10]);
  assert.equal(shotLine({distance: null}, {origin: [50, 10], cameraBearing: 0, goalDistanceIn: null}), null);
  assert.equal(shotLine({distance: 40}, null), null);
});

test('counts from the same spot stack instead of covering each other', () => {
  const placed = placeChips([{x: 10, y: 10, w: 30, h: 14}, {x: 12, y: 11, w: 30, h: 14}, {x: 90, y: 10, w: 30, h: 14}], 100);
  assert.deepEqual(placed.map(({y}) => y), [10, 26, 10]);
});

test('counts with no room left below stack upward and stay on the map', () => {
  const at = y => ({x: 10, y, w: 30, h: 14});
  assert.deepEqual(placeChips([at(90), at(90), at(90), at(130)], 100).map(({y}) => y), [90, 74, 58, 42]);
  assert.deepEqual(placeChips([at(130)], 100).map(({y}) => y), [93]);
});

test('a shot reads as one line with how each ball missed', () => {
  const [shot, blind] = runShots(shotRun([feed(16, 25), feed(20, 26, 'distance=34.6 rpm=2100 target=2110 hood=0.072 aimError=NaN source=camera')],
    [{burst: 25, balls: [ball('made'), ball('missed', 'short and left')]}]));
  assert.equal(shotDetail(shot), 'Burst 25 · 1 of 2 in · 41 in. away · 2229 rpm (target 2147) · aim off 3.4° · missed: short and left');
  assert.equal(shotDetail(blind), 'Burst 26 · not marked · 35 in. away · 2100 rpm (target 2110)');
});

test('what a shot waits on shows the number behind it, and falls back to the name', () => {
  const now = {rpm: 1929.4, targetRpm: 2100, offAimDeg: -23.2};
  assert.deepEqual(waitReasons('robot moving, flywheel slow, turret, no goal', now),
    ['robot moving', 'flywheel slow 1929/2100 rpm', 'turret 23° off', 'no goal']);
  assert.deepEqual(waitReasons('turret, flywheel fast', {rpm: null, targetRpm: null, offAimDeg: NaN}), ['turret not on target', 'flywheel fast']);
  assert.deepEqual(waitReasons('turret', {offAimDeg: 4.24}), ['turret 4.2° off']);
  assert.deepEqual(waitReasons('flywheel fast, turret', {rpm: 2116, targetRpm: 2113, offAimDeg: 1.24}),
    ['flywheel settling', 'turret settling']);
  assert.deepEqual(waitReasons('flywheel fast', {rpm: 2358, targetRpm: 0}), ['flywheel fast']);
  assert.deepEqual(waitReasons('robot moving, turret, no goal', {}), ['robot moving', 'no goal'], 'without a goal the turret has nothing to be on');
  assert.deepEqual(waitReasons('', now), []);
  assert.deepEqual(waitReasons(null, now), []);
});

test('a shot is red while it waits, orange while it skips something, green once a normal shot would feed', () => {
  const state = (shot, waitingOn, skipping) => { const s = shotState({shot, waitingOn, skipping}, {}); return s && [s.tone, s.label, s.reasons.join()]; };
  assert.deepEqual(state('normal', 'turret', ''), ['wait', 'NOT FEEDING', 'turret not on target']);
  assert.deepEqual(state('normal', '', ''), ['go', 'SHOOTING', '']);
  assert.deepEqual(state('kingshot', '', 'robot moving'), ['skip', 'KINGSHOT TRIGGERED', 'robot moving']);
  assert.deepEqual(state('kingshot', 'flywheel slow', 'robot moving, flywheel slow'), ['skip', 'KINGSHOT WAITING', 'robot moving,flywheel slow']);
  assert.deepEqual(state('kingshot', '', ''), ['go', 'KINGSHOT', 'ready anyway']);
  assert.deepEqual(state('kingshot', 'turret', ''), ['wait', 'NOT FEEDING', 'turret not on target']);
  assert.deepEqual(state('forced', '', 'no goal'), ['skip', 'FORCED AT TIME LIMIT', 'no goal']);
  assert.deepEqual(state('forced', '', ''), ['go', 'FORCED AT TIME LIMIT', 'ready anyway']);
  assert.equal(shotState({shot: '', waitingOn: '', skipping: ''}, {}), null);
  assert.equal(shotState({shot: null, waitingOn: null, skipping: null}, {}), null);
});

test('a kingshot saves the time from when it feeds until a normal shot would have', () => {
  const shot = [[1, 'kingshot'], [5, ''], [6, 'kingshot'], [8, ''], [9, 'kingshot'], [9.5, ''], [10, 'normal'], [11, '']];
  const waitingOn = [[1, 'flywheel slow'], [1.5, '']];
  const skipping = [[1, 'flywheel slow, turret'], [1.5, 'turret'], [3, ''], [6, 'robot moving'], [8, '']];
  const saved = time => { const s = kingshotSaved({shot, waitingOn, skipping}, time); return s && [Number(s.sec.toFixed(3)), s.final]; };
  assert.equal(saved(0.5), null);
  assert.equal(saved(1.2), null, 'not feeding yet');
  assert.deepEqual(saved(2), [0.5, false]);
  assert.deepEqual(saved(3), [1.5, true]);
  assert.deepEqual(saved(4.9), [1.5, true]);
  assert.equal(saved(5.5), null);
  assert.deepEqual(saved(7.9), [1.9, false], 'its end is not a normal shot feeding');
  assert.deepEqual(saved(9.2), [0, true], 'a normal shot would have fed at once');
  assert.equal(saved(10.5), null, 'not a kingshot');
  assert.equal(kingshotSaved({}, 1), null);
});

test('a shared copy answers the page from its own data, as the server would', async () => {
  const run = {overview: {id: 'a', name: 'Red.wpilog', report: {empty: false}}, playback: ['pose', 'gone'], problems: {problems: [], counts: {}},
    series: {pose: [[1000001, 1000000], [[8, 56, 0], [20, 60, null]]], battery: [[5, 0], [12.4, 12.3]], gone: [[], []]}};
  const packed = Buffer.from(await new Response(new Blob([JSON.stringify(run)]).stream().pipeThrough(new CompressionStream('gzip'))).arrayBuffer()).toString('base64');
  let reads = 0;
  const api = sharedApi({logs: [{id: 'a'}], labels: {matches: []}}, id => { reads++; assert.equal(id, 'a'); return packed; });
  assert.deepEqual(await api('/api/logs'), [{id: 'a'}]);
  assert.deepEqual((await api('/api/labels')).labels, {matches: []});
  const pose = [[1.000001, [8, 56, 0]], [2.000001, [20, 60, null]]];
  const opened = await api('/api/log?id=a');
  assert.deepEqual(opened, {...run.overview, playback: {pose, gone: []}});
  opened.playback.pose = 'moved';
  assert.deepEqual((await api('/api/log?id=a')).playback.pose, pose, 'the page may change the run it got');
  assert.deepEqual(await api('/api/problems?id=a'), run.problems);
  assert.deepEqual(await api('/api/series?id=a&channel=battery&channel=pose&channel=missing'), {battery: [[0.000005, 12.4], [0.000005, 12.3]], pose, missing: []});
  assert.equal(reads, 1);
});

test('HIVE tips read in time order, and a long gap says when it could have been', () => {
  const run = {startSec: 10, report: {hiveTips: {RED: [{side: 'FAR', afterSec: 20, tSec: 31}], BLUE: [{side: 'AUDIENCE', afterSec: 15, tSec: 15.4}]}}};
  assert.deepEqual(hiveTips(run).map(({alliance, tSec, text}) => [alliance, tSec, text]), [
    ['BLUE', 15.4, 'BLUE HIVE TIPPED: audience CELL up'],
    ['RED', 31, 'RED HIVE TIPPED: far CELL up, between 10.0 and 21.0 s']]);
  assert.deepEqual(tipCount(run), {value: '1–1', unit: 'red–blue'});
  assert.deepEqual(tipCount({report: {hiveTips: {RED: []}}}), {value: '0', unit: 'red'}, 'the other HIVE was never seen');
  for (const report of [{}, {hiveTips: {}}]) { assert.equal(tipCount({report}), null); assert.deepEqual(hiveTips({report}), []); }
});

test('the map shows the CELL the camera saw up, then what the robot logged, then the match setup', () => {
  const at = playback => hiveStates(playback, 5).RED;
  assert.deepEqual(at({'Hive/RED/raised': [[1, 'FAR_RAISED']], 'Hive/RED/state': [[2, 'AUDIENCE_RAISED']]}), {state: 'FAR_RAISED', logged: true});
  assert.deepEqual(at({'Hive/RED/raised': [[9, 'FAR_RAISED']], 'Hive/RED/state': [[2, 'FAR_RAISED']]}), {state: 'FAR_RAISED', logged: true});
  assert.deepEqual(at({}), {state: 'AUDIENCE_RAISED', logged: false});
});

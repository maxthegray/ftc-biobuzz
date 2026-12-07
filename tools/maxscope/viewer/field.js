import {finite, indexAt, sampleAt, fieldPoint, ROBOT_HALF_IN, TURRET_AXIS_FORWARD_IN, turretAim, tagSightings} from './core.mjs';
import {$, state, fmt, fmtTime, context, colors, problemColor} from './ui.js';
import {shownOverlays} from './overlays.js';
import {drawBiobuzz, drawTileNames, hiveStates} from './field-elements.js';

export function drawField() {
  if (!state.run || !$('field').clientWidth) return;
  const {ctx, width, height} = context($('field'));
  const length = state.run.fieldLengthIn, view = state.fieldView, size = Math.min(width - 78, height - 58);
  const left = (width - size) / 2 + 8, top = 17, cell = size / view.tiles;
  state.fieldGeometry = {left, top, size};
  const [fieldLeft, fieldTop] = fieldPoint([0, length], view, left, top, size), fieldSize = length / view.span * size;
  const expanded = view.tiles > 6;
  ctx.fillStyle = expanded ? colors['off-field'] : colors.field; ctx.fillRect(left, top, size, size);
  if (expanded) {
    ctx.save(); ctx.beginPath(); ctx.rect(left, top, size, size); ctx.rect(fieldLeft, fieldTop, fieldSize, fieldSize); ctx.clip('evenodd');
    ctx.strokeStyle = colors.hatch; ctx.lineWidth = 1; ctx.beginPath();
    for (let d = 0; d <= size * 2; d += 8) { ctx.moveTo(left + d, top); ctx.lineTo(left + d - size, top + size); }
    ctx.stroke(); ctx.restore();
    ctx.fillStyle = colors.field; ctx.fillRect(fieldLeft, fieldTop, fieldSize, fieldSize);
  }
  // Foam tile seams, then the walls over them.
  ctx.lineWidth = 2; ctx.strokeStyle = colors.grid; ctx.font = '9px ui-monospace, monospace';
  const labelEvery = Math.ceil(view.tiles / 6);
  for (let i = 0; i <= view.tiles; i++) {
    const at = i * cell, tileX = Math.round(view.minX / view.tile) + i, tileY = Math.round(view.minY / view.tile) + view.tiles - i;
    ctx.beginPath(); ctx.moveTo(left + at, top); ctx.lineTo(left + at, top + size); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(left, top + at); ctx.lineTo(left + size, top + at); ctx.stroke();
    const label = index => fmt(index * view.tile, index === 0 ? 0 : 1);
    ctx.fillStyle = colors['field-label'];
    if (tileX % labelEvery === 0) { ctx.textAlign = 'center'; ctx.fillText(label(tileX), left + at, top + size + 16); }
    if (tileY % labelEvery === 0) { ctx.textAlign = 'right'; ctx.fillText(label(tileY), left - 8, top + at + 3); }
  }
  ctx.strokeStyle = colors.wall; ctx.lineWidth = 2.5; ctx.strokeRect(fieldLeft, fieldTop, fieldSize, fieldSize);
  ctx.fillStyle = colors['field-caption']; ctx.textAlign = 'center';
  ctx.fillText('AUDIENCE WALL · +X →', left + size / 2, height - 4);
  // Along the left edge, clear of the tick labels.
  ctx.save(); ctx.translate(10, top + size / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = 'center'; ctx.fillText('+Y →', 0, 0); ctx.restore();
  ctx.save(); ctx.beginPath(); ctx.rect(left, top, size, size); ctx.clip();
  if ($('field-elements-toggle').checked) {
    const at = point => fieldPoint(point, view, left, top, size), scale = size / view.span;
    drawBiobuzz(ctx, {length, at, scale, colors, hives: hiveStates(state.run.playback, state.time)});
    drawTileNames(ctx, {length, at, colors});
  }
  const drawTrail = (trail, past, color) => {
    ctx.strokeStyle = color; ctx.lineWidth = past ? 2 : 1.5; ctx.beginPath();
    let connected = false;
    for (const [t, pose] of trail) {
      if (!Array.isArray(pose) || !pose.slice(0, 2).every(finite) || (past && t > state.time)) { connected = false; continue; }
      const [x, y] = fieldPoint(pose, view, left, top, size);
      if (connected) ctx.lineTo(x, y); else ctx.moveTo(x, y);
      connected = true;
    }
    ctx.stroke();
  };
  // Overlay runs under the open one, each in its own color: faint whole path, stronger played part.
  const overlays = shownOverlays();
  for (const overlay of overlays) {
    const color = colors.overlays[overlay.slot];
    ctx.globalAlpha = 0.18; drawTrail(overlay.trail, false, color);
    ctx.globalAlpha = 0.6; drawTrail(overlay.trail, true, color); ctx.globalAlpha = 1;
  }
  // When the graphs are detached on part of the run, a soft band under the path marks the stretch
  // they show, labelled in the corner; the trail's own played/unplayed colors stay on top. While
  // they follow playback there is no band: it would only trail the robot.
  const [windowStart, windowEnd] = state.window;
  const zoomed = !state.follow && windowEnd - windowStart < 0.9 * state.run.endSec;
  $('field-zoom').hidden = !zoomed;
  if (zoomed) {
    $('field-zoom-label').textContent = `Graphs show ${fmtTime(windowStart, 1)} to ${fmtTime(windowEnd, 1)}`;
    const series = state.run.playback.pose || [];
    const first = Math.max(0, indexAt(series, windowStart)), last = indexAt(series, windowEnd);
    const stride = Math.max(1, Math.ceil((last - first) / 3000));
    ctx.save(); ctx.globalAlpha = 0.22; ctx.lineWidth = 9; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.strokeStyle = colors['trail-window']; ctx.beginPath();
    let connected = false;
    for (let i = first; i <= last; i += stride) {
      const pose = series[i][1];
      if (!Array.isArray(pose) || !pose.slice(0, 2).every(finite)) { connected = false; continue; }
      const [px, py] = fieldPoint(pose, view, left, top, size);
      if (connected) ctx.lineTo(px, py); else ctx.moveTo(px, py);
      connected = true;
    }
    ctx.stroke(); ctx.restore();
  }
  drawTrail(state.trail || [], false, colors['trail-future']); drawTrail(state.trail || [], true, colors['trail-past']);

  const series = state.run.playback.pose || [];
  if (state.problemsOn) {
    ctx.lineWidth = 2;
    for (const item of state.problems) {
      const at = sampleAt(series, item.startSec);
      if (!Array.isArray(at) || !at.slice(0, 2).every(finite)) continue;
      const [px, py] = fieldPoint(at, view, left, top, size);
      ctx.strokeStyle = problemColor(item); ctx.beginPath();
      ctx.moveTo(px - 4, py - 4); ctx.lineTo(px + 4, py + 4); ctx.moveTo(px + 4, py - 4); ctx.lineTo(px - 4, py + 4); ctx.stroke();
    }
  }
  // Each overlay's robot at the cursor, tagged with its letter, once that run has started.
  const radius = Math.max(5, ROBOT_HALF_IN * size / view.span);
  for (const overlay of overlays) {
    const poses = overlay.series.get('pose') || [];
    const ghost = state.time >= (poses[0]?.[0] ?? Infinity) ? sampleAt(poses, state.time) : null;
    if (!Array.isArray(ghost) || !ghost.slice(0, 3).every(finite)) continue;
    const color = colors.overlays[overlay.slot];
    const [gx, gy] = fieldPoint(ghost, view, left, top, size);
    ctx.save(); ctx.translate(gx, gy); ctx.rotate(-ghost[2]);
    drawRobot(ctx, radius, color);
    ctx.restore();
    ctx.globalAlpha = 1; ctx.font = '600 10px Inter, system-ui, sans-serif'; ctx.textAlign = 'center';
    ctx.fillStyle = color; ctx.fillText(overlay.letter, gx, gy - radius * 1.5 - 3);
  }
  const pose = sampleAt(series, state.time);
  const valid = Array.isArray(pose) && pose.length >= 3 && pose.slice(0, 3).every(finite);
  $('pose-x').textContent = fmt(pose?.[0]); $('pose-y').textContent = fmt(pose?.[1]); $('pose-h').textContent = fmt(finite(pose?.[2]) ? pose[2] * 180 / Math.PI : null, 1);
  $('pose-h').title = `${fmt(pose?.[2], 3)} rad`;
  const index = indexAt(series, state.time);
  const age = index >= 0 ? state.time - series[index][0] : null;
  const outside = valid && (pose[0] < 0 || pose[1] < 0 || pose[0] > length || pose[1] > length);
  const [x, y] = valid ? fieldPoint(pose, view, left, top, size) : [];
  const offView = valid && (x < left || x > left + size || y < top || y > top + size);
  $('pose-status').textContent = !valid ? 'No valid pose at this time' : offView ? 'Pose is beyond the view' : outside ? 'Pose is outside the field' : age > 0.25 ? `Last pose ${fmt(age)} s ago` : '';
  // The turret: a solid ray where the camera points, and while it sees the goal a dashed line to
  // it, ending in a dot where its distance is known. Rays without a distance run off the view.
  const showTurret = !$('field-turret-option').hidden && $('field-turret-toggle').checked;
  const angle = value => value === null ? '—' : `${value >= 0 ? '+' : ''}${fmt(value, 1)}°`;
  const aim = showTurret && valid ? turretAim(pose, state.run.playback, state.time) : null;
  $('turret-status').hidden = !showTurret;
  $('turret-status').textContent = !aim ? 'No turret angle'
    : `camera ${angle(aim.angleDeg)}${aim.goalDeg === null ? ' · no goal' : ` · goal ${angle(aim.goalDeg)}`}${aim.goalDistanceIn === null ? '' : ` · ${fmt(aim.goalDistanceIn, 0)} in`}`;
  if (aim && !offView) {
    // Every tag in the frame, from where the camera was when it took the image: a thin ray, and a
    // labelled dot where the Full 3D solve placed it.
    ctx.font = '9px ui-monospace, monospace'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    for (const tag of tagSightings(state.run.playback, state.time)) {
      const [fromX, fromY] = fieldPoint(tag.origin, view, left, top, size);
      const end = tag.point ?? [tag.origin[0] + Math.cos(tag.bearing) * view.span * 2, tag.origin[1] + Math.sin(tag.bearing) * view.span * 2];
      const [tagX, tagY] = fieldPoint(end, view, left, top, size);
      ctx.strokeStyle = colors.tag; ctx.lineWidth = 1; ctx.globalAlpha = 0.6; ctx.setLineDash(tag.point ? [] : [2, 3]);
      ctx.beginPath(); ctx.moveTo(fromX, fromY); ctx.lineTo(tagX, tagY); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
      if (tag.point) {
        ctx.fillStyle = colors.tag; ctx.fillRect(tagX - 3, tagY - 3, 6, 6);
        ctx.fillStyle = colors['lane-ink']; ctx.fillText(String(tag.id), tagX + 5, tagY);
      }
    }
    ctx.textBaseline = 'alphabetic';
    const [startX, startY] = fieldPoint(aim.origin, view, left, top, size);
    const ray = (bearing, lengthIn) => fieldPoint([aim.origin[0] + Math.cos(bearing) * lengthIn, aim.origin[1] + Math.sin(bearing) * lengthIn], view, left, top, size);
    if (aim.goalBearing !== null) {
      const [goalX, goalY] = ray(aim.goalBearing, aim.goalDistanceIn ?? view.span * 2);
      ctx.strokeStyle = colors.goal; ctx.lineWidth = 1.5; ctx.setLineDash([6, 4]);
      ctx.beginPath(); ctx.moveTo(startX, startY); ctx.lineTo(goalX, goalY); ctx.stroke(); ctx.setLineDash([]);
      if (aim.goalPoint) { ctx.fillStyle = colors.goal; ctx.beginPath(); ctx.arc(goalX, goalY, 4, 0, Math.PI * 2); ctx.fill(); }
    }
    const [endX, endY] = ray(aim.cameraBearing, aim.goalDistanceIn ?? view.span * 2);
    ctx.strokeStyle = colors.turret; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(startX, startY); ctx.lineTo(endX, endY); ctx.stroke();
  }
  // The view holds the robot's body; its heading arrow may reach past it, so it isn't clipped.
  ctx.restore(); ctx.save();
  if (offView) {
    const edgeX = Math.min(left + size - 2, Math.max(left + 2, x)), edgeY = Math.min(top + size - 2, Math.max(top + 2, y));
    ctx.translate(edgeX, edgeY); ctx.rotate(Math.atan2(y - edgeY, x - edgeX));
    ctx.fillStyle = colors['robot-arrow']; ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(-12, -6); ctx.lineTo(-12, 6); ctx.closePath(); ctx.fill();
  } else if (valid) {
    const radius = Math.max(5, ROBOT_HALF_IN * size / view.span);
    ctx.translate(x, y); ctx.rotate(-pose[2]);
    drawRobot(ctx, radius, colors.lime);
    if (aim) drawTurret(ctx, TURRET_AXIS_FORWARD_IN * size / view.span, radius, aim.angleDeg, colors.turret);
    // With overlays on, the open run's robot is A, matching the overlay bar.
    if (overlays.length) {
      ctx.rotate(pose[2]); ctx.font = '600 10px Inter, system-ui, sans-serif'; ctx.textAlign = 'center';
      ctx.fillStyle = colors.lime; ctx.fillText('A', 0, -radius * 1.5 - 3);
    }
  }
  ctx.restore();
}

// The robot marker, already translated and rotated to the pose (+x is the front): a chassis
// outline, a wheel pod in each corner, and a heading line from the centre to the front edge.
function drawRobot(ctx, radius, color) {
  ctx.lineJoin = 'round';
  ctx.globalAlpha = 0.16; ctx.fillStyle = color; ctx.fillRect(-radius, -radius, radius * 2, radius * 2);
  ctx.globalAlpha = 1; ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.strokeRect(-radius, -radius, radius * 2, radius * 2);
  const length = radius * 0.62, width = radius * 0.34, inset = radius * 0.1;
  ctx.globalAlpha = 0.75; ctx.fillStyle = color;
  for (const x of [-1, 1]) for (const y of [-1, 1]) {
    ctx.fillRect(x * (radius - inset) - (x > 0 ? length : 0), y * (radius - inset) - (y > 0 ? width : 0), length, width);
  }
  ctx.globalAlpha = 1; ctx.lineWidth = 2; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(radius, 0); ctx.stroke();
  ctx.beginPath(); ctx.arc(0, 0, Math.max(2, radius * 0.12), 0, Math.PI * 2); ctx.fill();
  ctx.lineCap = 'butt';
}

// The turret on the robot marker (already at the pose, +x the front): a ring on its axis and a
// barrel along its angle, CCW from the front.
function drawTurret(ctx, axisForward, radius, angleDeg, color) {
  ctx.save(); ctx.translate(axisForward, 0); ctx.rotate(-angleDeg * Math.PI / 180);
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2; ctx.lineCap = 'round';
  ctx.globalAlpha = 0.35; ctx.beginPath(); ctx.arc(0, 0, radius * 0.45, 0, Math.PI * 2); ctx.fill();
  ctx.globalAlpha = 1; ctx.stroke();
  ctx.lineWidth = Math.max(2, radius * 0.18); ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(radius * 0.95, 0); ctx.stroke();
  ctx.restore();
}

// A click on the field canvas in field inches, with a pick radius of about 12 px, or null when it
// falls outside the drawn field view.
export function fieldInches(event) {
  const geometry = state.fieldGeometry, view = state.fieldView;
  if (!geometry || !view) return null;
  const rect = $('field').getBoundingClientRect();
  const x = (event.clientX - rect.left - geometry.left) / geometry.size, y = (event.clientY - rect.top - geometry.top) / geometry.size;
  if (x < 0 || x > 1 || y < 0 || y > 1) return null;
  return {at: [view.minX + x * view.span, view.minY + (1 - y) * view.span], radiusIn: Math.max(3, 12 / geometry.size * view.span)};
}

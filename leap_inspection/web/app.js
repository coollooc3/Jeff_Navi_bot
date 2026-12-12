'use strict';

const $ = (id) => document.getElementById(id);
const canvas = $('map-canvas');
const ctx = canvas.getContext('2d');
const stationStates = {
  marker_ok: ['正常', 'ok'], marker_mismatch: ['标记不符', 'warn'],
  marker_not_detected: ['未检出', 'warn'], camera_no_data: ['相机无数据', 'warn'],
};
const taskStates = {
  IDLE: ['等待启动', ''], RUNNING: ['巡检中', 'active'], CANCELING: ['正在取消', 'active'],
  CANCELED: ['已取消', ''], COMPLETED: ['巡检完成', 'ok'], FAILED: ['任务中止', 'warn'],
};
const eventLabels = {
  navigation_requested: '派发导航', arrived: '到站', settled: '停稳后开启观察', inspection_saved: '保存检查结果',
  swap_requested: '提交现场布置', swap_finished: '现场布置确认',
};
let state = null;
let connected = false;
let pending = false;
let selected = null;
let inspectorOpen = false;
let firstLoad = true;
let draft = null;
let sceneOptionsKey = '';
let rowsKey = '';
let eventsKey = '';
let mapImage = null;
let mapKey = '';
let view = null;
let zoom = 1;
let offsetX = 0;
let offsetY = 0;
let drag = null;

function text(tag, value, className) {
  const element = document.createElement(tag);
  element.textContent = value;
  if (className) element.className = className;
  return element;
}

function makeDraft() {
  const catalog = state.catalog || state.stations;
  const stations = new Map(catalog.map((point) => [point.name, point]));
  const order = new Map(state.stations.map((point) => [point.name, point.expected_id]));
  const names = [...order.keys(), ...stations.keys()].filter((name, index, items) => items.indexOf(name) === index);
  return names.flatMap((name) => {
    const point = stations.get(name);
    return point ? [{...point, enabled: order.has(name), value: String(order.get(name) ?? point.expected_id)}] : [];
  });
}

function chosenRoute() {
  const enabled = (draft || []).filter((point) => point.enabled);
  if (!enabled.length || enabled.some((point) => !/^\d{1,2}$/.test(point.value) || Number(point.value) > 49)) return null;
  return enabled.map((point) => ({name: point.name, expected_id: Number(point.value)}));
}

function renderDraftFields() {
  const entries = draft.map((point, index) => {
    const row = text('li', '', `draft-stop${point.enabled ? '' : ' inactive'}`);
    const station = text('label', '', 'station-include');
    const enable = document.createElement('input');
    enable.type = 'checkbox';
    enable.checked = point.enabled;
    enable.setAttribute('aria-label', `纳入 ${point.name} 工位`);
    enable.addEventListener('change', () => {
      point.enabled = enable.checked;
      row.classList.toggle('inactive', !point.enabled);
      marker.disabled = !point.enabled;
      render();
    });
    station.append(enable, text('strong', `${point.name} 工位`));
    const buttons = text('div', '', 'order-controls');
    for (const [delta, label] of [[-1, '上移'], [1, '下移']]) {
      const button = text('button', delta < 0 ? '↑' : '↓');
      const target = index + delta;
      button.type = 'button';
      button.setAttribute('aria-label', `${label} ${point.name} 工位`);
      button.dataset.move = `${point.name}:${delta}`;
      button.disabled = target < 0 || target >= draft.length;
      button.addEventListener('click', () => {
        [draft[index], draft[target]] = [draft[target], draft[index]];
        renderDraftFields();
        const moveButtons = [...$('draft-stations').querySelectorAll('button[data-move]')];
        const next = moveButtons.find((item) => item.dataset.move === button.dataset.move && !item.disabled)
          || moveButtons.find((item) => item.dataset.move === `${point.name}:${-delta}`);
        next?.focus();
        render();
      });
      buttons.append(button);
    }
    const field = text('label', '预期编号', 'marker-field');
    const marker = document.createElement('input');
    marker.type = 'number';
    marker.min = '0';
    marker.max = '49';
    marker.required = true;
    marker.value = point.value;
    marker.disabled = !point.enabled;
    marker.setAttribute('aria-label', `${point.name} 工位预期编号`);
    marker.addEventListener('input', () => { point.value = marker.value; render(); });
    field.append(marker);
    row.append(station, buttons, field);
    return row;
  });
  $('draft-stations').replaceChildren(...entries);
}

function renderedStations() {
  if (state?.mode === 'live' && state.state === 'IDLE' && draft) return draft.filter((point) => point.enabled);
  return state?.stations || [];
}

function selectStation(name, showLive = false) {
  selected = name;
  inspectorOpen = Boolean(name) || showLive;
  renderImage();
  for (const button of $('stations').querySelectorAll('button')) {
    button.setAttribute('aria-pressed', String(button.dataset.station === name));
  }
  drawMap();
}

function renderImage() {
  if (!state) return;
  $('inspector').hidden = !inspectorOpen;
  if (!inspectorOpen) return;
  const result = state.results.find((item) => item.station === selected);
  const station = renderedStations().find((item) => item.name === selected);
  const camera = selected ? null : state.camera;
  const url = result?.evidence_url || camera?.url;
  $('camera').hidden = !url;
  $('camera-empty').hidden = Boolean(url);
  if (url && $('camera').getAttribute('src') !== url) $('camera').src = url;
  $('camera').alt = selected ? selected + ' 工位巡检留存照片' : '车载相机实时画面';
  $('camera-empty').textContent = selected ? (result ? '本次检查没有留存照片' : '尚无检查记录') : '等待相机画面';
  $('image-source').textContent = selected ? '工位记录' : '实时影像';
  $('camera-heading').textContent = selected ? '工位 ' + selected : '车载相机';
  $('camera-reset').hidden = !selected || state.mode !== 'live';
  $('marker-ids').hidden = !selected;
  $('expected-id').textContent = result?.expected_id ?? station?.value ?? station?.expected_id ?? '—';
  $('observed-id').textContent = result?.observed_ids?.length ? result.observed_ids.join(', ') :
    (result?.observed_ids?.length === 0 ? '未检出' : '—');
  $('image-caption').textContent = result ? (stationStates[result.status]?.[0] || result.status) :
    (selected ? '等待巡检结果' : (camera ? (camera.stamp_ns / 1e9).toFixed(2) + ' s · 仿真时间' : '尚未收到图像'));
  $('image-caption').className = result && result.status !== 'marker_ok' ? 'warn' : '';
}

function renderRows() {
  const points = renderedStations();
  const key = JSON.stringify([points, state.results, state.state, state.current_station,
    state.inspecting, state.navigation_status]);
  if (key === rowsKey) return;
  rowsKey = key;
  const results = new Map(state.results.map((result) => [result.station, result]));
  const focused = document.activeElement?.dataset.station;
  const rows = points.map((station) => {
    const result = results.get(station.name);
    const current = state.current_station === station.name;
    let [label, kind] = stationStates[result?.status] || ['待检查', ''];
    if (!result && current && state.state === 'RUNNING') [label, kind] = [state.inspecting ? '正在检查' : '前往工位', 'active'];
    if (!result && state.state === 'FAILED') {
      if (!current) label = '未执行';
      else [label, kind] = [['ABORTED', 'REJECTED'].includes(state.navigation_status) ? '导航失败' : '任务中止', 'warn'];
    }
    if (!result && state.state === 'CANCELED') label = current ? '已取消' : '未执行';
    const row = document.createElement('li');
    const button = text('button', '', 'station ' + kind);
    button.type = 'button';
    button.dataset.station = station.name;
    button.setAttribute('aria-controls', 'inspector');
    button.setAttribute('aria-pressed', String(selected === station.name));
    button.setAttribute('aria-label', '查看 ' + station.name + ' 工位记录，' + label);
    const detail = text('span', '', 'station-detail');
    detail.append(text('strong', label), text('small', '预期 ' + (station.value ?? station.expected_id)));
    const symbol = text('span', ({ok:'✓', warn:'!', active:'→'})[kind] || '·', 'station-symbol');
    symbol.setAttribute('aria-hidden', 'true');
    button.append(text('span', station.name, 'station-id'), detail, symbol);
    button.addEventListener('click', () => selectStation(station.name));
    row.append(button);
    return row;
  });
  $('stations').replaceChildren(...rows);
  if (focused) Array.from($('stations').querySelectorAll('button')).find((b) => b.dataset.station === focused)?.focus();
  $('table-empty').hidden = rows.length > 0;
}

function renderEvents() {
  const key = JSON.stringify(state.events);
  if (key === eventsKey) return;
  eventsKey = key;
  const origin = state.events[0]?.stamp_ns || 0;
  $('event-count').textContent = state.events.length;
  $('events').replaceChildren(...state.events.map((event) => {
    const face = {front:'正面', back:'反面', hidden:'移走标牌'}[event.face];
    const detail = event.status ? ` · ${stationStates[event.status]?.[0] || event.status}` :
      (event.event === 'swap_finished' && !event.success ? ' · 失败' : (face ? ` · ${face}` : ''));
    const row = document.createElement('li');
    row.append(text('time', `+${((event.stamp_ns - origin) / 1e9).toFixed(1)} s`),
      text('span', `${event.station} · ${eventLabels[event.event] || event.event}${detail}`));
    return row;
  }));
}

function renderScene(live) {
  const select = $('scene-station');
  const catalog = state.catalog || state.stations;
  const key = JSON.stringify(catalog.map((point) => point.name));
  if (key !== sceneOptionsKey) {
    const previous = select.value;
    sceneOptionsKey = key;
    select.replaceChildren(...catalog.map((point) => {
      const item = text('option', `${point.name} 工位`);
      item.value = point.name;
      return item;
    }));
    if (catalog.some((point) => point.name === previous)) select.value = previous;
    else if (catalog.some((point) => point.name === 'B')) select.value = 'B';
  }
  const point = catalog.find((item) => item.name === select.value);
  const sign = state.scene?.[select.value];
  const id = sign?.face === 'back' ? point?.alternate_id : point?.expected_id;
  let label = live ? '等待场景确认' : '现场布置需要实时仿真';
  if (sign?.pending) label = '等待 Gazebo 确认';
  else if (sign?.face) {
    label = sign.face === 'hidden' ? '标牌已移走' : `可见牌面 ${id} 号`;
    if (live && !sign.available) label += ' · 当前锁定';
  }
  if ($('sign-detail').textContent !== label) $('sign-detail').textContent = label;
  for (const button of $('scene-actions').querySelectorAll('button')) {
    const face = button.dataset.face;
    const marker = face === 'front' ? point?.expected_id : point?.alternate_id;
    button.hidden = face === 'back' && marker == null;
    button.textContent = face === 'hidden' ? '移走标牌' : `显示 ${marker ?? '—'} 号`;
    button.setAttribute('aria-pressed', String(face === sign?.face));
    button.disabled = !connected || !live || !sign?.available || sign.pending || pending || face === sign.face;
  }
}

function render() {
  const live = state?.mode === 'live';
  $('connection').textContent = connected ? (live ? (state.ready ? '仿真已就绪' : '等待仿真') : '回放记录') : '连接已断开';
  $('connection').dataset.kind = connected ? (state.ready || !live ? 'ok' : '') : 'bad';
  if (!state) return;
  const busy = ['RUNNING', 'CANCELING'].includes(state.state);
  $('route').textContent = renderedStations().map((point) => point.name).join(' → ') || '请选择工位';
  $('mode').textContent = live ? '实时仿真' : '仿真回放';
  $('connection').hidden = !live && connected;
  $('camera-open').hidden = !live;
  $('scene-editor').hidden = !live;
  document.querySelector('.actions').hidden = !live;
  $('robot-legend').hidden = !state.robot;
  if (selected && !renderedStations().some((p) => p.name === selected)) selectStation(null);
  const route = chosenRoute();
  $('route-editor').hidden = !draft?.length;
  $('task-fields').disabled = busy || pending || !connected;
  $('editor-title').textContent = live ? '编排任务' : '试编任务单';
  $('draft-summary').textContent = route ? route.map((point) => point.name).join(' → ') : '待确认';
  $('draft-note').textContent = busy ? '本轮任务正在执行' : (!route ?
    '至少选择一个工位，并填入 0–49 的整数。' : (live ? '预期编号用于检查。翻牌请展开“布置现场”。' : '草稿可编辑 · 启动需要实时仿真'));
  const changing = Object.values(state.scene || {}).some((sign) => sign.pending);
  $('start').disabled = !connected || !live || !state.ready || busy || pending || changing || !route;
  $('cancel').disabled = !connected || !live || state.state !== 'RUNNING' || pending;
  renderScene(live);
  const [label, kind] = taskStates[state.state] || [state.state, ''];
  $('task-state').textContent = label;
  $('task-state').className = `task-state ${kind}`;
  $('count').textContent = `${state.completed} / ${state.total}`;
  $('reason').hidden = !state.reason;
  $('reason').textContent = state.reason;
  $('coordinates').textContent = state.robot ? `x ${state.robot.x.toFixed(2)} / y ${state.robot.y.toFixed(2)} m` :
    (live ? '位姿待更新' : '地图回放 · 工位位置');
  renderRows();
  renderEvents();
  renderImage();
  if (state.map) {
    const key = JSON.stringify(state.map);
    if (key !== mapKey) {
      mapKey = key;
      mapImage = new Image();
      mapImage.onload = drawMap;
      mapImage.src = state.map.url;
    }
  }
  drawMap();
}

function position(point) {
  return [view.x + (point.x - state.map.origin_x) / state.map.resolution * view.scale,
    view.y + (state.map.height - (point.y - state.map.origin_y) / state.map.resolution) * view.scale];
}

function positionInspector(width, height) {
  const panel = $('inspector');
  if (panel.hidden || getComputedStyle(panel).position === 'static') return;
  const pad = 10;
  const w = panel.offsetWidth;
  const h = panel.offsetHeight;
  const clamp = (v, max) => Math.max(pad, Math.min(v, max - pad));
  const points = renderedStations();
  const anchor = points.find((p) => p.name === selected);
  const locations = points.map(position);
  if (state.robot) locations.push(position(state.robot));
  let left = width - w - pad, top = pad;
  if (anchor) {
    const [x, y] = position(anchor);
    const offsets = [[x + 36, y - h * .45], [x - w - 36, y - h * .45],
      [x - w * .5, y - h - 30], [x - w * .5, y + 30]];
    let best = Infinity;
    for (const [cx, cy] of offsets) {
      const l = clamp(cx, width - w), t = clamp(cy, height - h);
      const hidden = locations.filter(([px, py]) => px >= l - 17 && px <= l + w + 17 && py >= t - 17 && py <= t + h + 17).length;
      const coversTools = l + w > width - 130 && t + h > height - 49;
      const score = hidden * 10000 + Number(coversTools) * 600 + Math.abs(l - cx) + Math.abs(t - cy);
      if (score < best) { best = score; left = l; top = t; }
    }
    const edgeX = Math.max(left, Math.min(left + w, x));
    const edgeY = Math.max(top, Math.min(top + h, y));
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(edgeX, edgeY);
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#777c72';
    ctx.stroke();
  }
  panel.style.left = left + 'px';
  panel.style.top = top + 'px';
}

function drawMap() {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const density = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * density) || canvas.height !== Math.round(height * density)) {
    canvas.width = Math.round(width * density);
    canvas.height = Math.round(height * density);
  }
  ctx.setTransform(density, 0, 0, density, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const map = state?.map;
  const loaded = map && mapImage?.complete && mapImage.naturalWidth;
  $('map-empty').hidden = !!loaded;
  view = null;
  if (!loaded || width <= 20 || height <= 20) return;
  const pad = Math.min(52, width * 0.07, height * 0.075);
  const scale = Math.min((width - pad * 2) / map.width, (height - pad * 2) / map.height) * zoom;
  view = {scale, x: (width - map.width * scale) / 2 + offsetX, y: (height - map.height * scale) / 2 + offsetY};
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(mapImage, view.x, view.y, map.width * scale, map.height * scale);
  ctx.beginPath();
  renderedStations().forEach((station, index) => {
    const [x, y] = position(station);
    if (index === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = '#738377';
  ctx.setLineDash([5, 5]);
  ctx.stroke();
  ctx.setLineDash([]);

  positionInspector(width, height);
  for (const station of renderedStations()) {
    const [x, y] = position(station);
    const result = state.results.find((item) => item.station === station.name);
    const warning = result && result.status !== 'marker_ok';
    const active = state.state === 'RUNNING' && state.current_station === station.name;
    const accent = warning ? '#86482d' : '#38564a';
    if (selected === station.name || active) {
      ctx.beginPath();
      ctx.arc(x, y, 18, 0, Math.PI * 2);
      ctx.lineWidth = 1;
      ctx.strokeStyle = accent;
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.arc(x, y, 13, 0, Math.PI * 2);
    ctx.fillStyle = warning || active ? accent : '#f7f7f0';
    ctx.fill();
    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.fillStyle = warning || active ? '#fff' : accent;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.font = 'bold 12px Consolas, monospace';
    ctx.fillText(station.name, x, y + 0.5);
  }
  if (state.robot) {
    const [x, y] = position(state.robot);
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-state.robot.yaw);
    ctx.beginPath();
    ctx.moveTo(12, 0);
    ctx.lineTo(-6, -7);
    ctx.lineTo(-3, 0);
    ctx.lineTo(-6, 7);
    ctx.closePath();
    ctx.fillStyle = '#244b43';
    ctx.fill();
    ctx.strokeStyle = '#fffdf7';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.restore();
  }
}

function zoomBy(factor) {
  zoom = Math.max(1, Math.min(4, zoom * factor));
  if (zoom === 1) offsetX = offsetY = 0;
  drawMap();
}

$('zoom-in').addEventListener('click', () => zoomBy(1.25));
$('zoom-out').addEventListener('click', () => zoomBy(0.8));
$('fit').addEventListener('click', () => { zoom = 1; offsetX = offsetY = 0; drawMap(); });
canvas.addEventListener('pointerdown', (event) => {
  if (event.button !== 0 || !view) return;
  drag = {x: event.clientX, y: event.clientY, offsetX, offsetY};
  canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener('pointermove', (event) => {
  if (!drag || zoom === 1) return;
  offsetX = drag.offsetX + event.clientX - drag.x;
  offsetY = drag.offsetY + event.clientY - drag.y;
  drawMap();
});
canvas.addEventListener('pointerup', (event) => {
  if (drag && view && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 5) {
    const bounds = canvas.getBoundingClientRect();
    const station = renderedStations().find((point) => {
      const [x, y] = position(point);
      return Math.hypot(event.clientX - bounds.left - x, event.clientY - bounds.top - y) <= 18;
    });
    if (station) selectStation(station.name);
  }
  drag = null;
});
canvas.addEventListener('pointercancel', () => { drag = null; });
const mapResize = new ResizeObserver(drawMap);
mapResize.observe(canvas);
mapResize.observe($('inspector'));

function showNotice(message, error) {
  $('notice').hidden = false;
  $('notice').textContent = message;
  $('notice').classList.toggle('error', error);
}

function receiveState(data) {
  state = data;
  connected = true;
  if (!draft) {
    draft = makeDraft();
    renderDraftFields();
    inspectorOpen = state.mode === 'live';
  }
  if (firstLoad && state.mode === 'replay') {
    const anomaly = state.results.find((result) => result.status !== 'marker_ok' && result.evidence_url);
    selected = (anomaly || state.results.find((result) => result.status !== 'marker_ok') || state.results[0])?.station || null;
    inspectorOpen = Boolean(selected);
  }
  firstLoad = false;
}

async function refresh() {
  try {
    const response = await fetch('/api/state', {signal: AbortSignal.timeout(2500)});
    if (!response.ok) throw new Error('State API unavailable');
    receiveState(await response.json());
  } catch {
    connected = false;
  }
  render();
}

async function command(action, data) {
  pending = true;
  render();
  try {
    const response = await fetch(`/api/${action}`, {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(data), signal: AbortSignal.timeout(5000)});
    const result = await response.json();
    showNotice(result.message, !result.ok);
    if (result.ok && action === 'start') selectStation(null, true);
  } catch {
    showNotice('控制台暂时无法连接，请查看当前任务状态。', true);
  } finally {
    await refresh();
    pending = false;
    render();
  }
}

$('start').addEventListener('click', () => {
  const route = chosenRoute();
  if (route) command('start', {route});
});
$('cancel').addEventListener('click', () => command('cancel', {}));
$('scene-station').addEventListener('change', () => renderScene(state?.mode === 'live'));
$('scene-actions').addEventListener('click', (event) => {
  const face = event.target.dataset.face;
  if (face) command('scene', {name: $('scene-station').value, face});
});
function openCamera() {
  selectStation(null, true);
  $('inspector-close').focus({preventScroll: true});
}

function closeInspector() {
  const trigger = Array.from($('stations').querySelectorAll('button')).find((b) => b.dataset.station === selected);
  selectStation(null);
  (trigger || $('camera-open')).focus({preventScroll: true});
}
$('camera-open').addEventListener('click', openCamera);
$('camera-reset').addEventListener('click', openCamera);
$('inspector-close').addEventListener('click', closeInspector);
document.addEventListener('keydown', (event) => {
  if (event.key === 'Escape' && inspectorOpen) closeInspector();
});

async function poll() {
  await refresh();
  setTimeout(poll, 400);
}
const savedRun = $('saved-run');
if (savedRun) {
  receiveState(JSON.parse(savedRun.textContent));
  render();
} else {
  poll();
}

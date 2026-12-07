const byId = (id) => document.getElementById(id);
const operator = document.body.dataset.role === 'operator';
const token = document.querySelector('meta[name="operator-token"]').content;
const btnDispatch = byId('dispatch-btn');
const srcSelect = byId('src-select');
const dstSelect = byId('dst-select');
const canvas = byId('aisle');
const ctx = canvas.getContext('2d');
let submitting = false;
let initializedSelects = false;

byId('role').textContent = operator ? 'Operator' : 'Guest · read-only';

function draw(state) {
  const scale = 42;
  const px = (x) => 380 + x * scale;
  const py = (y) => 200 - y * scale;

  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Warehouse floor
  ctx.fillStyle = '#f3f6f3';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  // Central cross-aisle
  ctx.fillStyle = '#e5ece5';
  ctx.fillRect(18, py(1.9), canvas.width - 36, 3.8 * scale);

  // Yellow aisle lines
  ctx.strokeStyle = '#bc8629';
  ctx.lineWidth = 1.5;
  for (const y of [1.9, -1.9]) {
    ctx.beginPath();
    ctx.moveTo(18, py(y));
    ctx.lineTo(canvas.width - 18, py(y));
    ctx.stroke();
  }

  // All 8 warehouse racks (4 north, 4 south)
  const rackXs = [-5.45, -1.78, 1.89, 5.56];
  for (const rx of rackXs) {
    for (const ry of [3.36, -3.36]) {
      ctx.fillStyle = '#ebf2f7';
      ctx.fillRect(px(rx - 1.595), py(ry + 0.58), 3.19 * scale, 1.16 * scale);
      ctx.strokeStyle = '#d9671e';
      ctx.lineWidth = 2;
      ctx.strokeRect(px(rx - 1.595), py(ry + 0.58), 3.19 * scale, 1.16 * scale);
      ctx.fillStyle = '#1c4974';
      for (const dx of [-1.55, 0, 1.55]) {
        for (const dy of [-0.53, 0.53]) {
          ctx.fillRect(px(rx + dx) - 2.5, py(ry + dy) - 2.5, 5, 5);
        }
      }
    }
  }

  // Home / Park
  ctx.strokeStyle = '#7c9489';
  ctx.lineWidth = 1.5;
  ctx.strokeRect(px(-1.50 - 0.45), py(-1.04 + 0.35), 0.90 * scale, 0.70 * scale);
  ctx.fillStyle = '#486358';
  ctx.font = '600 10px system-ui';
  ctx.textAlign = 'center';
  ctx.fillText('Home', px(-1.50), py(-1.04 - 0.52));

  // Managed locations (floor bays and active rack slots)
  const inv = state.inventory || {};
  for (const [id, info] of Object.entries(inv)) {
    const [cx, cy] = info.center;
    const isFloor = info.kind === 'floor';
    ctx.strokeStyle = info.state === 'Occupied' ? '#ba862e' : '#0e7c61';
    ctx.lineWidth = 1.8;
    ctx.setLineDash(isFloor ? [] : [3, 3]);
    ctx.strokeRect(px(cx - 0.40), py(cy + 0.35), 0.80 * scale, 0.70 * scale);
    ctx.setLineDash([]);
    ctx.fillStyle = '#17382f';
    ctx.font = '700 10px system-ui';
    ctx.fillText(id, px(cx), py(cy + (cy > 0 && !isFloor ? 0.55 : -0.52)));
  }

  // Pallets & Cartons
  const pallets = state.pallets || {};
  for (const pid of ['1', '2']) {
    const p = pallets[pid];
    if (!p) continue;
    const [pxPos, pyPos, pzPos] = p;
    ctx.fillStyle = pzPos > 0.15 ? '#bd7330' : '#c8843d';
    ctx.fillRect(px(pxPos - 0.32), py(pyPos + 0.28), 0.64 * scale, 0.56 * scale);

    // Carton
    ctx.fillStyle = pid === '1' ? '#a86528' : '#2d7a5b';
    ctx.fillRect(px(pxPos - 0.18), py(pyPos + 0.18), 0.36 * scale, 0.36 * scale);

    ctx.fillStyle = '#fff';
    ctx.font = '700 9px monospace';
    ctx.fillText(`P${pid}`, px(pxPos), py(pyPos - 0.04));
  }

  // Stacker Robot
  if (state.robot) {
    const [rx, ry, ryaw = 0] = state.robot;
    ctx.save();
    ctx.translate(px(rx), py(ry));
    ctx.rotate(-ryaw);
    ctx.fillStyle = '#087c73';
    ctx.beginPath();
    ctx.roundRect(-15, -12, 30, 24, 5);
    ctx.fill();
    ctx.fillStyle = '#9bd836';
    ctx.fillRect(9, -10, 4, 4);
    ctx.fillRect(9, 6, 4, 4);
    ctx.fillStyle = '#3a5952';
    ctx.fillRect(12, -7, 20, 3);
    ctx.fillRect(12, 4, 20, 3);
    ctx.restore();
  }
}

function setItems(node, entries) {
  node.replaceChildren(...entries.map(([text, style]) => {
    const li = document.createElement('li');
    li.textContent = text;
    li.className = style || '';
    return li;
  }));
}

function syncInventoryList(inv) {
  const list = byId('inventory-list');
  const rows = Object.entries(inv).map(([id, info]) => {
    const div = document.createElement('div');
    const dt = document.createElement('dt');
    const b = document.createElement('b');
    b.textContent = id;
    dt.appendChild(b);
    dt.appendChild(document.createTextNode(info.label));
    const dd = document.createElement('dd');
    dd.dataset.state = info.state;
    dd.textContent = info.cargo ? `Pallet ${info.cargo}` : info.state;
    div.appendChild(dt);
    div.appendChild(dd);
    return div;
  });
  list.replaceChildren(...rows);
}

function syncSelectors(inv) {
  if (!operator) return;
  const entries = Object.entries(inv);
  if (!entries.length) return;
  if (!initializedSelects) {
    for (const [id, info] of entries) {
      const o1 = document.createElement('option');
      o1.value = id;
      o1.textContent = `${id} · ${info.label}`;
      srcSelect.appendChild(o1);
      const o2 = o1.cloneNode(true);
      dstSelect.appendChild(o2);
    }
    srcSelect.value = 'A';
    dstSelect.value = 'N2E';
    initializedSelects = true;
  }
  for (const opt of srcSelect.options) {
    const info = inv[opt.value];
    opt.disabled = info?.state !== 'Occupied';
    opt.textContent = `${opt.value} · ${info.label}${info.cargo ? ` (Pallet ${info.cargo})` : ' (Empty)'}`;
  }
  for (const opt of dstSelect.options) {
    const info = inv[opt.value];
    opt.disabled = info?.state !== 'Empty' || opt.value === srcSelect.value;
    opt.textContent = `${opt.value} · ${info.label}${info.cargo ? ` (Occupied)` : ' (Empty)'}`;
  }
}

function show(state) {
  byId('connection').textContent = state.online ? 'Simulation live' : 'Waiting for simulation';
  byId('connection').dataset.online = String(state.online);

  const inv = state.inventory || {};
  syncInventoryList(inv);
  syncSelectors(inv);

  const { task, phases = [], events = [] } = state;
  byId('task-status').textContent = task?.status || 'Idle';
  const current = phases.findIndex((phase) => phase.id === task?.phase);
  setItems(byId('phases'), phases.map(({ label }, index) => [
    label,
    task?.status === 'Completed' || index < current ? 'done' :
      index === current && task?.status === 'Running' ? 'current' : '',
  ]));

  setItems(byId('events'), events.length ?
    events.slice().reverse().map(({ text }) => [text]) : [['Waiting for dispatch.']]);

  if (operator) {
    const busy = submitting || !state.online || ['Queued', 'Running'].includes(task?.status);
    const s = srcSelect.value;
    const d = dstSelect.value;
    const valid = s && d && s !== d && inv[s]?.state === 'Occupied' && inv[d]?.state === 'Empty';
    btnDispatch.disabled = busy || !valid;
  }

  draw(state);
}

if (operator) {
  btnDispatch.addEventListener('click', async () => {
    if (submitting) return;
    submitting = true;
    btnDispatch.disabled = true;
    try {
      const response = await fetch('/api/tasks', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', 'X-Stacker-Operator': token },
        body: JSON.stringify({ source: srcSelect.value, destination: dstSelect.value }),
      });
      byId('feedback').textContent = (await response.json()).message;
    } catch {
      byId('feedback').textContent = 'Unable to reach dispatch server.';
    } finally {
      submitting = false;
      await refresh();
    }
  });
}

async function refresh() {
  try {
    const response = await fetch('/api/state', { cache: 'no-store' });
    if (!response.ok) throw new Error('No live state');
    show(await response.json());
  } catch {
    byId('connection').textContent = 'Disconnected';
    byId('connection').dataset.online = 'false';
    if (operator) btnDispatch.disabled = true;
  }
}

async function poll() {
  await refresh();
  setTimeout(poll, 400);
}

// Mobile bottom tab navigation
const tabButtons = document.querySelectorAll('[data-tab-btn]');
if (!operator) {
  document.body.dataset.mobileTab = 'schematic';
}
for (const btn of tabButtons) {
  btn.classList.toggle('active', btn.dataset.tabBtn === document.body.dataset.mobileTab);
  btn.addEventListener('click', () => {
    document.body.dataset.mobileTab = btn.dataset.tabBtn;
    for (const b of tabButtons) b.classList.toggle('active', b === btn);
  });
}

// Register PWA service worker
if ('serviceWorker' in navigator) {
  navigator.serviceWorker.register('/sw.js').catch(() => {});
}

draw({});
poll();

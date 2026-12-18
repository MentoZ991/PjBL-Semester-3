// Real-Time Web Digital Twin & Telemetry Logger for ESP32 Inverted Pendulum
let port = null, reader = null, writer = null;
let keepReading = false;
let isRecording = false;
let csvRows = [];

const history = { angle: [], target: [], cart: [], maxLen: 220 };
let latest = {
  state: 'IDLE', ms: 0, angle: 180.0, omega: 0.0,
  cart: 0.0, cartVel: 0.0, target: 180.0, pwm: 0,
  p: 0, i: 0, d: 0, halfRail: 125.0, safeLimit: 105.0
};

const el = (id) => document.getElementById(id);
const twinCtx = el('twinCanvas').getContext('2d');
const chartCtx = el('chartCanvas').getContext('2d');

function appendLog(line) {
  const box = el('serialLog');
  box.textContent += line + '\n';
  if (box.textContent.length > 8000) box.textContent = box.textContent.slice(-6000);
  box.scrollTop = box.scrollHeight;
}

async function sendCommand(cmd) {
  if (!writer) { appendLog('[WARN] Belum terhubung ke ESP32.'); return; }
  const data = new TextEncoder().encode(cmd.trim() + '\n');
  await writer.write(data);
  appendLog('> ' + cmd.trim());
}

function updateBadge(state) {
  const b = el('stateBadge');
  b.textContent = state;
  b.className = 'badge ' + (
    state === 'RUN' ? 'badge-run' :
    state === 'ARMED' || state === 'CENTERING' ? 'badge-armed' :
    state === 'FAULT' ? 'badge-fault' : 'badge-idle'
  );
}

function parseLine(line) {
  if (line.startsWith('$TEL,')) {
    const parts = line.split(',');
    if (parts.length >= 14) {
      latest.state     = parts[1];
      latest.ms        = parseInt(parts[2], 10) || 0;
      latest.angle     = parseFloat(parts[3]) || 180;
      latest.omega     = parseFloat(parts[4]) || 0;
      latest.cart      = parseFloat(parts[5]) || 0;
      latest.cartVel   = parseFloat(parts[6]) || 0;
      latest.target    = parseFloat(parts[7]) || 180;
      latest.pwm       = parseInt(parts[8], 10) || 0;
      latest.p         = parseFloat(parts[9]) || 0;
      latest.i         = parseFloat(parts[10]) || 0;
      latest.d         = parseFloat(parts[11]) || 0;
      latest.halfRail  = parseFloat(parts[12]) || 125;
      latest.safeLimit = parseFloat(parts[13]) || 105;

      updateBadge(latest.state);
      el('kpiAngle').textContent  = latest.angle.toFixed(2) + '°';
      el('kpiOmega').textContent  = latest.omega.toFixed(1);
      el('kpiCart').textContent   = latest.cart.toFixed(1);
      el('kpiTarget').textContent = latest.target.toFixed(2) + '°';
      el('kpiPwm').textContent    = latest.pwm;
      el('kpiPid').textContent    = `${latest.p.toFixed(0)} / ${latest.i.toFixed(0)} / ${latest.d.toFixed(0)}`;

      history.angle.push(latest.angle);
      history.target.push(latest.target);
      history.cart.push(latest.cart);
      if (history.angle.length > history.maxLen) {
        history.angle.shift(); history.target.shift(); history.cart.shift();
      }

      if (isRecording) {
        csvRows.push([
          latest.ms, latest.state, latest.angle.toFixed(2), latest.omega.toFixed(1),
          latest.cart.toFixed(1), latest.cartVel.toFixed(1), latest.target.toFixed(2),
          latest.pwm, latest.p.toFixed(1), latest.i.toFixed(1), latest.d.toFixed(1)
        ].join(','));
        el('recCount').textContent = csvRows.length;
      }
    }
    return;
  }
  appendLog(line);
}

function drawDigitalTwin() {
  const c = el('twinCanvas'), ctx = twinCtx;
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  const railY = h * 0.78;
  const railLeft = 70, railRight = w - 70;
  const railSpanPx = railRight - railLeft;
  const halfRail = Math.max(50, latest.halfRail);
  const pxPerMm = (railSpanPx / 2) / halfRail;
  const centerX = w / 2;

  // Rail line & safe limits
  ctx.strokeStyle = '#334155'; ctx.lineWidth = 6;
  ctx.beginPath(); ctx.moveTo(railLeft, railY); ctx.lineTo(railRight, railY); ctx.stroke();

  const safeOffset = latest.safeLimit * pxPerMm;
  ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 2; ctx.setLineDash([5, 4]);
  [centerX - safeOffset, centerX + safeOffset].forEach(sx => {
    ctx.beginPath(); ctx.moveTo(sx, railY - 22); ctx.lineTo(sx, railY + 22); ctx.stroke();
  });
  ctx.setLineDash([]);

  // Center mark
  ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(centerX, railY - 14); ctx.lineTo(centerX, railY + 14); ctx.stroke();

  // Cart
  const cartX = Math.max(railLeft, Math.min(railRight, centerX + latest.cart * pxPerMm));
  ctx.fillStyle = '#0284c7';
  ctx.fillRect(cartX - 28, railY - 16, 56, 32);
  ctx.strokeStyle = '#bae6fd'; ctx.lineWidth = 2;
  ctx.strokeRect(cartX - 28, railY - 16, 56, 32);

  // Pendulum rod (180 deg = straight up, 0 deg = straight down)
  const radFromUp = ((latest.angle - 180.0) * Math.PI) / 180.0;
  const rodLen = 145;
  const tipX = cartX + Math.sin(radFromUp) * rodLen;
  const tipY = (railY - 16) - Math.cos(radFromUp) * rodLen;

  ctx.strokeStyle = '#f97316'; ctx.lineWidth = 6; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(cartX, railY - 16); ctx.lineTo(tipX, tipY); ctx.stroke();

  ctx.fillStyle = '#fbbf24';
  ctx.beginPath(); ctx.arc(tipX, tipY, 9, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#f8fafc';
  ctx.beginPath(); ctx.arc(cartX, railY - 16, 5, 0, Math.PI * 2); ctx.fill();
}

function drawChart() {
  const c = el('chartCanvas'), ctx = chartCtx;
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  // Grid midline (180 deg / 0 mm)
  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();

  const plotSeries = (arr, minV, maxV, color) => {
    if (arr.length < 2) return;
    ctx.strokeStyle = color; ctx.lineWidth = 2;
    ctx.beginPath();
    arr.forEach((v, idx) => {
      const x = (idx / (history.maxLen - 1)) * w;
      const norm = (v - minV) / (maxV - minV);
      const y = h - Math.max(0, Math.min(1, norm)) * h;
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  };

  plotSeries(history.target, 165, 195, '#64748b');
  plotSeries(history.angle, 165, 195, '#f97316');
  plotSeries(history.cart, -125, 125, '#38bdf8');

  ctx.fillStyle = '#f97316'; ctx.font = '11px monospace'; ctx.fillText('■ Sudut (165°–195°)', 12, 16);
  ctx.fillStyle = '#38bdf8'; ctx.fillText('■ Posisi Cart (±125 mm)', 160, 16);
  ctx.fillStyle = '#94a3b8'; ctx.fillText('■ Target Sudut', 335, 16);
}

function renderLoop() {
  drawDigitalTwin();
  drawChart();
  requestAnimationFrame(renderLoop);
}
requestAnimationFrame(renderLoop);

el('btnConnect').addEventListener('click', async () => {
  if (!('serial' in navigator)) {
    alert('Browser tidak mendukung Web Serial API. Gunakan Chrome atau Edge versi terbaru.');
    return;
  }
  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    writer = port.writable.getWriter();
    keepReading = true;
    el('btnConnect').disabled = true;
    el('btnDisconnect').disabled = false;
    updateBadge('CONNECTED');
    await sendCommand('WEB ON');

    const decoder = new TextDecoderStream();
    port.readable.pipeTo(decoder.writable);
    reader = decoder.readable.getReader();
    let buffer = '';
    while (keepReading) {
      const { value, done } = await reader.read();
      if (done) break;
      buffer += value;
      const lines = buffer.split('\n');
      buffer = lines.pop();
      lines.forEach(l => { if (l.trim()) parseLine(l.trim()); });
    }
  } catch (err) {
    appendLog('[ERR] ' + err.message);
  }
});

el('btnDisconnect').addEventListener('click', async () => {
  keepReading = false;
  try {
    await sendCommand('WEB OFF');
    if (reader) { await reader.cancel(); reader = null; }
    if (writer) { writer.releaseLock(); writer = null; }
    if (port) { await port.close(); port = null; }
  } catch (_) {}
  el('btnConnect').disabled = false;
  el('btnDisconnect').disabled = true;
  updateBadge('DISCONNECTED');
});

document.querySelectorAll('[data-cmd]').forEach(btn => {
  btn.addEventListener('click', () => sendCommand(btn.dataset.cmd));
});

document.querySelectorAll('.btn-apply').forEach(btn => {
  btn.addEventListener('click', () => {
    const val = el(btn.dataset.input).value;
    sendCommand(`${btn.dataset.param} ${val}`);
  });
});

el('cmdForm').addEventListener('submit', (e) => {
  e.preventDefault();
  const val = el('cmdInput').value.trim();
  if (val) { sendCommand(val); el('cmdInput').value = ''; }
});

el('btnClearLog').addEventListener('click', () => { el('serialLog').textContent = ''; });

el('btnRecord').addEventListener('click', () => {
  isRecording = !isRecording;
  el('btnRecord').textContent = isRecording ? 'Stop Rekam CSV' : 'Mulai Rekam CSV';
  el('btnRecord').className = isRecording ? 'btn btn-danger btn-sm' : 'btn btn-success btn-sm';
});

el('btnResetBuf').addEventListener('click', () => {
  csvRows = [];
  el('recCount').textContent = '0';
});

el('btnExportCsv').addEventListener('click', () => {
  if (csvRows.length === 0) { alert('Belum ada data CSV yang direkam.'); return; }
  const header = 'ms,state,angle_deg,omega_deg_s,cart_mm,cart_vel_mm_s,target_deg,pwm_10bit,pid_p,pid_i,pid_d\n';
  const blob = new Blob([header + csvRows.join('\n')], { type: 'text/csv;charset=utf-8;' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `pendulum_log_${Date.now()}.csv`;
  a.click();
});

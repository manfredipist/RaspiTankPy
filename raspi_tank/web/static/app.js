'use strict';
/* RaspiTank GUI: one WebSocket for commands, telemetry, map and video (see web/server.py). */
(() => {
  const $ = (id) => document.getElementById(id);
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const DEG = Math.PI / 180;
  const TURN_GAIN_KEYS = 0.6;
  const COLORS = { accent: '#3fd8c8', robot: '#5aa9ff', ok: '#4cd07d', warn: '#f5b041', danger: '#ef5350', muted: '#7d8b9c', line: '#243040' };
  const LASER_NAMES = { front: 'centro', left: 'sinistra 30°', right: 'destra 30°' };

  const S = {
    cfg: null, tele: null, map: null, trail: [], videoOn: true, lastResultT: null, local: { th: 0, tu: 0 },
    nav: { waypoints: [], plans: [], route: null }, preview: null, mode: null, pending: null, pop: null,
    sessionBanner: false, sessionDismissed: false,
  };
  const ROUTE_COLOR = '#e8eef5', PIN_COLOR = COLORS.warn;

  function el(tag, props = {}, ...kids) {
    const n = document.createElement(tag);
    for (const [k, v] of Object.entries(props)) {
      if (v === undefined || v === null || v === false) continue;
      if (k === 'text') n.textContent = v;
      else if (k === 'class') n.className = v;
      else if (k.startsWith('on')) n.addEventListener(k.slice(2), v);
      else n.setAttribute(k, v === true ? '' : v);
    }
    n.append(...kids);
    return n;
  }

  // ------------------------------------------------------------------ toast
  let toastTimer = null;
  function toast(text, kind = 'ok') {
    const el = $('toast');
    el.textContent = text;
    el.className = 'toast ' + kind;
    el.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, 4500);
  }

  // ------------------------------------------------------------------ websocket link
  const link = {
    ws: null, retry: 500, pingId: 0, pings: new Map(),
    connect() {
      const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
      ws.binaryType = 'arraybuffer';
      this.ws = ws;
      ws.onopen = () => { this.retry = 500; setConnected(true); this.send({ t: 'video', on: S.videoOn }); };
      ws.onclose = () => {
        setConnected(false);
        setTimeout(() => this.connect(), this.retry);
        this.retry = Math.min(this.retry * 2, 4000);
      };
      ws.onmessage = (ev) => (typeof ev.data === 'string' ? onText(JSON.parse(ev.data)) : onBinary(ev.data));
    },
    send(obj) {
      if (this.ws && this.ws.readyState === WebSocket.OPEN) { this.ws.send(JSON.stringify(obj)); return true; }
      return false;
    },
    ping() {
      const id = ++this.pingId;
      this.pings.set(id, performance.now());
      if (this.pings.size > 10) this.pings.delete(this.pings.keys().next().value);
      this.send({ t: 'ping', id });
    },
  };
  setInterval(() => link.ping(), 1000);

  function setConnected(on) {
    $('conn').classList.toggle('online', on);
    $('conn-text').textContent = on ? 'Connesso' : 'Disconnesso';
    $('conn').title = on ? 'Connesso al robot' : 'Disconnesso dal robot';
    if (!on) { $('rtt').textContent = '— ms'; S.tele = null; }
  }

  const action = (name, args) => link.send(args ? { t: 'action', name, args } : { t: 'action', name });
  // actions the robot may refuse until the user has seen the risks (incomplete map...)
  function confirmable(name, args) { S.pending = { name, args }; action(name, args); }
  function emergencyStop() {
    keys.clear(); padKeys.clear();
    document.querySelectorAll('.padbtn.active').forEach((b) => b.classList.remove('active'));
    link.send({ t: 'stop' });
  }

  function onText(m) {
    if (m.t === 'state') { S.tele = m; renderTelemetry(m); }
    else if (m.t === 'nav') { S.nav = m; renderNav(); }
    else if (m.t === 'hello') {
      S.cfg = m.config;
      $('sim-badge').hidden = !m.config.sim;
      $('legend-truth').hidden = !m.config.sim;
      const ses = m.config.session;
      S.sessionBanner = !!(ses && ses.restored) && !S.sessionDismissed;
      if (ses) $('session-text').textContent = `Mappa e posizione ripristinate (salvate il ${ses.saved_at}). Hai spostato il robot mentre era spento?`;
    } else if (m.t === 'pong') {
      const t0 = link.pings.get(m.id);
      if (t0 !== undefined) { link.pings.delete(m.id); $('rtt').textContent = `${(performance.now() - t0).toFixed(0)} ms`; }
    } else if (m.t === 'result') {
      if (m.needs_confirm) { openRisk(m); return; }
      toast(m.message || m.error || 'Fatto', m.ok ? 'ok' : 'err');
      if (m.name === 'plan_save' && m.ok) planSaved();
    }
  }

  // ------------------------------------------------------------------ binary: video + map
  const video = $('video');
  const vctx = video.getContext('2d');
  let vFrames = 0, vBytes = 0;
  setInterval(() => {
    $('cam-meta').textContent = S.videoOn ? `${vFrames} fps · ${(vBytes / 1024).toFixed(0)} kB/s` : 'video in pausa';
    vFrames = 0; vBytes = 0;
  }, 1000);

  async function onBinary(buf) {
    const type = new Uint8Array(buf, 0, 1)[0];
    if (type === 1) {
      try {
        const bmp = await createImageBitmap(new Blob([new Uint8Array(buf, 1)], { type: 'image/jpeg' }));
        if (video.width !== bmp.width || video.height !== bmp.height) { video.width = bmp.width; video.height = bmp.height; }
        vctx.drawImage(bmp, 0, 0);
        bmp.close();
        $('video-empty').hidden = true;
        vFrames++; vBytes += buf.byteLength;
      } finally {
        link.send({ t: 'ack' });     // flow control: the robot sends the next frame only now
      }
    } else if (type === 2) {
      const hlen = new DataView(buf).getUint32(1);
      const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 5, hlen)));
      const bmp = await createImageBitmap(new Blob([new Uint8Array(buf, 5 + hlen)], { type: 'image/png' }));
      if (S.map) S.map.bmp.close();
      S.map = { ...header, bmp };
      S.trail = header.trail || [];
    }
  }

  // ------------------------------------------------------------------ telemetry → DOM
  const fmtDist = (cm) => (cm < 100 ? `${cm.toFixed(0)} cm` : `${(cm / 100).toFixed(2)} m`);
  const SRC = { keyboard: 'Tastiera', gamepad: 'Controller', pad: 'Schermo', script: 'Script', disconnect: '—', release: '—' };

  function resultText(r) {
    if (!r.ok) return `${r.label}: ${r.error}`;
    if (r.name === 'calib_mag') return `Magnetometro calibrato: campo ${r.field_ut} µT, assi ${r.axes_calibrated}`;
    if (r.name === 'calib_gyro') return `Giroscopio calibrato (bias ${r.bias_dps.join(' / ')} °/s)`;
    if (r.name === 'calib_speed') return `Velocità calibrata: ${r.speed_mps.toFixed(3)} m/s al 100% (spostamento ${r.moved_cm} cm)`;
    if (r.name === 'goto') return `Arrivato a ${r.goal || 'destinazione'}`;
    if (r.name === 'plan') return `Piano ${r.plan} completato`;
    return `${r.label} completata`;
  }

  function renderFan(f) {
    const box = $('fan');
    box.classList.toggle('running', f.on);
    box.querySelectorAll('[data-fan]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.fan === f.mode)));
    const how = f.mode === 'auto' ? `automatica: si accende da ${f.on_c}°C, si spegne a ${f.off_c}°C` : 'comandata a mano';
    box.title = `Ventola ${f.on ? 'accesa' : 'spenta'} (${how}) · GPIO ${f.gpio}`;
  }

  function renderTelemetry(m) {
    const cfg = S.cfg || {};
    const { imu, drive, pose } = m;

    $('sys').textContent = `sensori ${m.sys.loop_hz} Hz` + (m.sys.cpu_temp != null ? ` · CPU ${m.sys.cpu_temp}°C` : '');
    if (m.fan) renderFan(m.fan);
    const task = drive.task;
    $('mode').textContent = task ? task.label : 'Manuale';
    $('mode').classList.toggle('busy', !!task);
    $('task').hidden = !task;
    if (task) {
      $('task-label').textContent = task.label;
      $('task-pct').textContent = `${Math.round(task.progress * 100)}%`;
      $('task-bar').style.width = `${task.progress * 100}%`;
      const parts = [];
      if (task.name === 'plan') parts.push(`passo ${task.step}/${task.steps}: ${task.step_label}${task.left_s != null ? ` (${task.left_s} s)` : ''}${task.repeat ? ` · giro ${task.lap}` : ''}`);
      if (task.planning) parts.push('calcolo il percorso…');
      else if (task.remaining_m != null) parts.push(`mancano ${task.remaining_m.toFixed(1)} m`);
      if (task.unknown) parts.push('zona inesplorata: vado piano');
      const sub = $('task-sub');
      sub.hidden = !parts.length;
      sub.textContent = parts.join(' · ');
      sub.classList.toggle('warn', !!task.unknown);
    }
    const r = drive.result;
    if (r && S.lastResultT !== null && r.t !== S.lastResultT) toast(resultText(r), r.ok ? 'ok' : 'err');
    S.lastResultT = r ? r.t : 0;

    // camera overlays
    $('blocked').hidden = !drive.blocked;
    if (drive.blocked) $('blocked').textContent = `Ostacolo davanti (${LASER_NAMES[drive.blocked_by] || drive.blocked_by}): avanzamento bloccato`;
    $('fault').hidden = !drive.fault;
    if (drive.fault) $('fault').textContent = `Motori fermi: ${drive.fault}`;
    $('qr').hidden = !m.sys.qr;
    if (m.sys.qr) $('qr').textContent = `QR: ${m.sys.qr}`;

    // distances
    const stopOf = (name) => (cfg.stop_cm && cfg.stop_cm[name]) || cfg.front_stop_cm || 25;
    const maxCm = (cfg.max_range_m || 3.6) * 100;
    document.querySelectorAll('.dist').forEach((el) => {
      const v = m.lasers[el.dataset.name];
      el.classList.remove('warn', 'danger', 'none');
      const bar = el.querySelector('.dist-bar div');
      const val = el.querySelector('.dist-val');
      if (v == null) {
        el.classList.add('none');
        val.textContent = `> ${(maxCm / 100).toFixed(1)} m`;
        bar.style.width = '100%';
        bar.style.opacity = 0.25;
        return;
      }
      bar.style.opacity = 1;
      bar.style.width = `${clamp(v / maxCm, 0, 1) * 100}%`;
      val.textContent = fmtDist(v);
      const stop = stopOf(el.dataset.name);
      if (v < stop) el.classList.add('danger');
      else if (v < stop * 2) el.classList.add('warn');
    });
    drawRadar(m.lasers, stopOf);

    // attitude + heading
    $('pitch').textContent = `${imu.pitch.toFixed(1)}°`;
    $('roll').textContent = `${imu.roll.toFixed(1)}°`;
    drawHorizon(imu.pitch, imu.roll);
    const absolute = imu.heading_source === 'fused';
    const yaw = absolute ? imu.yaw : imu.yaw_gyro;
    $('yaw').textContent = `${yaw.toFixed(1)}°`;
    $('hsrc').textContent = absolute ? 'giro + magnetometro' : 'giroscopio (relativa)';
    drawCompass(yaw, absolute);
    const mag = $('mag-state');
    mag.classList.remove('good', 'bad');
    if (!imu.has_mag) { mag.textContent = 'Magnetometro assente'; mag.classList.add('bad'); }
    else if (!imu.mag_calibrated) { mag.textContent = 'Magnetometro da calibrare'; mag.classList.add('bad'); }
    else if (imu.mag_ok) { mag.textContent = `Magnetometro OK · ${imu.mag_ut} µT`; mag.classList.add('good'); }
    else { mag.textContent = `Campo disturbato${imu.mag_ut ? ` · ${imu.mag_ut} µT` : ''}`; mag.classList.add('bad'); }
    $('imu-meta').textContent = `${imu.chip} · ${imu.rate_hz} Hz${imu.temp != null ? ` · ${imu.temp}°C` : ''}`;
    $('btn-calib-mag').disabled = !imu.has_mag;

    // drive
    setTrack('track-l', drive.tracks[0]);
    setTrack('track-r', drive.tracks[1]);
    $('src').textContent = SRC[drive.source] || (drive.source ? drive.source : '—');
    if (performance.now() - limitTouched > 1500) {
      limit.value = Math.round(drive.limit * 100);
      $('limit-val').textContent = `${limit.value}%`;
    }

    // map
    $('map-meta').textContent = `${m.map.free_m2.toFixed(1)} m² esplorati` + (m.map.enabled ? '' : ' · in pausa');
    const pauseBtn = $('btn-map-pause');
    pauseBtn.classList.toggle('on', !m.map.enabled);
    pauseBtn.setAttribute('aria-pressed', String(!m.map.enabled));
    $('map-pose').textContent =
      `x ${pose.x.toFixed(2)}  y ${pose.y.toFixed(2)}  θ ${pose.th.toFixed(0)}°  ·  ${pose.odo.toFixed(1)} m (${pose.laser_pct}% laser) · v ${pose.speed_mps.toFixed(2)} m/s ±${pose.speed_sd_pct.toFixed(0)}%`;
    $('session-banner').hidden = !(S.sessionBanner && pose.odo < 0.3);
  }

  function setTrack(id, v) {
    const el = $(id);
    el.style.width = `${Math.abs(v) * 50}%`;
    el.style.left = v >= 0 ? '50%' : `${50 - Math.abs(v) * 50}%`;
  }

  // ------------------------------------------------------------------ small canvases
  function hidpi(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const w = canvas.width / (canvas._dpr || 1), h = canvas.height / (canvas._dpr || 1);
    if (canvas._dpr !== dpr) {
      canvas.width = w * dpr; canvas.height = h * dpr; canvas._dpr = dpr;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return [ctx, w, h];
  }

  function drawHorizon(pitch, roll) {
    const [ctx, W, H] = hidpi($('horizon'));
    const R = W / 2 - 6, px = 3;    // px per degree of pitch
    ctx.clearRect(0, 0, W, H);
    ctx.save();
    ctx.translate(W / 2, H / 2);
    ctx.beginPath(); ctx.arc(0, 0, R, 0, 2 * Math.PI); ctx.clip();
    ctx.rotate(-roll * DEG);
    ctx.translate(0, pitch * px);
    ctx.fillStyle = '#16314d'; ctx.fillRect(-2 * R, -4 * R, 4 * R, 4 * R);
    ctx.fillStyle = '#3a2c1c'; ctx.fillRect(-2 * R, 0, 4 * R, 4 * R);
    ctx.strokeStyle = '#e8eef5'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(-2 * R, 0); ctx.lineTo(2 * R, 0); ctx.stroke();
    ctx.lineWidth = 1; ctx.fillStyle = 'rgba(232,238,245,.8)'; ctx.font = '9px ui-monospace, Menlo, monospace';
    ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    for (let d = -30; d <= 30; d += 10) {
      if (!d) continue;
      const y = -d * px, w = d % 20 === 0 ? 28 : 16;
      ctx.beginPath(); ctx.moveTo(-w, y); ctx.lineTo(w, y); ctx.stroke();
      ctx.fillText(String(Math.abs(d)), w + 4, y);
    }
    ctx.restore();
    // fixed aircraft symbol and bezel
    ctx.save();
    ctx.translate(W / 2, H / 2);
    ctx.strokeStyle = COLORS.warn; ctx.lineWidth = 3; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(-40, 0); ctx.lineTo(-14, 0); ctx.lineTo(-6, 7); ctx.moveTo(40, 0); ctx.lineTo(14, 0); ctx.lineTo(6, 7); ctx.stroke();
    ctx.fillStyle = COLORS.warn; ctx.beginPath(); ctx.arc(0, 0, 3, 0, 2 * Math.PI); ctx.fill();
    ctx.strokeStyle = COLORS.line; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(0, 0, R, 0, 2 * Math.PI); ctx.stroke();
    ctx.rotate(-roll * DEG);
    ctx.fillStyle = '#e8eef5';
    ctx.beginPath(); ctx.moveTo(0, -R + 2); ctx.lineTo(-5, -R + 11); ctx.lineTo(5, -R + 11); ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  function drawCompass(yaw, absolute) {
    const [ctx, W, H] = hidpi($('compass'));
    const R = W / 2 - 6;
    const heading = ((-yaw % 360) + 360) % 360;     // clockwise, like a real compass
    ctx.clearRect(0, 0, W, H);
    ctx.save();
    ctx.translate(W / 2, H / 2);
    ctx.fillStyle = '#0e141c'; ctx.beginPath(); ctx.arc(0, 0, R, 0, 2 * Math.PI); ctx.fill();
    ctx.strokeStyle = COLORS.line; ctx.lineWidth = 2; ctx.stroke();
    ctx.rotate(-heading * DEG);
    for (let a = 0; a < 360; a += 10) {
      const major = a % 30 === 0;
      ctx.strokeStyle = major ? '#9fb0c3' : '#3a4a5e'; ctx.lineWidth = major ? 1.5 : 1;
      const s = Math.sin(a * DEG), c = -Math.cos(a * DEG);
      ctx.beginPath(); ctx.moveTo(s * (R - 2), c * (R - 2)); ctx.lineTo(s * (R - (major ? 12 : 7)), c * (R - (major ? 12 : 7))); ctx.stroke();
    }
    const labels = absolute ? ['N', 'E', 'S', 'O'] : ['0', '90', '180', '270'];
    ctx.font = '600 13px system-ui, sans-serif'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    labels.forEach((l, i) => {
      const a = i * 90 * DEG;
      ctx.fillStyle = absolute && i === 0 ? COLORS.danger : '#c9d4e0';
      ctx.save(); ctx.translate(Math.sin(a) * (R - 24), -Math.cos(a) * (R - 24)); ctx.rotate(heading * DEG); ctx.fillText(l, 0, 0); ctx.restore();
    });
    ctx.restore();
    ctx.save();
    ctx.translate(W / 2, H / 2);
    ctx.fillStyle = COLORS.robot;
    ctx.beginPath(); ctx.moveTo(0, -R + 1); ctx.lineTo(-7, -R - 8 + 14); ctx.lineTo(7, -R - 8 + 14); ctx.closePath(); ctx.fill();
    ctx.fillStyle = '#e8eef5'; ctx.font = '600 20px ui-monospace, Menlo, monospace'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(`${heading.toFixed(0)}°`, 0, 0);
    ctx.restore();
  }

  function drawRadar(lasers, stopOf) {
    const [ctx, W, H] = hidpi($('radar'));
    const cfg = S.cfg;
    ctx.clearRect(0, 0, W, H);
    if (!cfg) return;
    const ox = W / 2, oy = H - 22, scale = (H - 30) / 2.0;   // 2 m to the top edge
    ctx.strokeStyle = '#1c2632'; ctx.lineWidth = 1;
    for (let r = 0.5; r <= 2.0; r += 0.5) { ctx.beginPath(); ctx.arc(ox, oy, r * scale, Math.PI, 2 * Math.PI); ctx.stroke(); }
    const fov = (cfg.fov_deg || 15) * DEG;
    for (const [name, [mx, my, ma]] of Object.entries(cfg.mounts)) {
      const d = lasers[name];
      const a = -Math.PI / 2 - ma * DEG;          // robot forward = up on screen
      const sx = ox - my * scale, sy = oy - mx * scale;
      const r = d == null ? 2.0 : Math.min(d / 100, 2.0);
      const stopCm = stopOf(name);
      const col = d == null ? '#2a3442' : d < stopCm ? COLORS.danger : d < 2 * stopCm ? COLORS.warn : COLORS.accent;
      ctx.fillStyle = col + (d == null ? '' : '40');
      ctx.beginPath(); ctx.moveTo(sx, sy); ctx.arc(sx, sy, r * scale, a - fov, a + fov); ctx.closePath(); ctx.fill();
      if (d != null && d / 100 <= 2.0) {
        ctx.strokeStyle = col; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(sx, sy, r * scale, a - fov, a + fov); ctx.stroke();
      }
    }
    ctx.fillStyle = COLORS.robot;
    ctx.fillRect(ox - 9, oy - 12, 18, 24);
    ctx.fillStyle = '#0b0f14'; ctx.beginPath(); ctx.moveTo(ox, oy - 10); ctx.lineTo(ox - 5, oy - 3); ctx.lineTo(ox + 5, oy - 3); ctx.fill();
  }

  function drawStick(th, tu) {
    const [ctx, W, H] = hidpi($('stick'));
    const R = W / 2 - 6;
    ctx.clearRect(0, 0, W, H);
    ctx.save(); ctx.translate(W / 2, H / 2);
    ctx.strokeStyle = COLORS.line; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(0, 0, R, 0, 2 * Math.PI); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(-R, 0); ctx.lineTo(R, 0); ctx.moveTo(0, -R); ctx.lineTo(0, R); ctx.stroke();
    const active = th || tu;
    ctx.fillStyle = active ? COLORS.robot : '#3a4a5e';
    ctx.beginPath(); ctx.arc(-tu * R, -th * R, 9, 0, 2 * Math.PI); ctx.fill();
    ctx.restore();
  }

  // ------------------------------------------------------------------ map view
  class MapView {
    constructor(canvas) {
      this.c = canvas; this.ctx = canvas.getContext('2d');
      this.scale = 70;          // CSS px per metre
      this.cx = 0; this.cy = 0; // world point at the centre of the canvas
      this.follow = true;
      new ResizeObserver(() => this.resize()).observe(canvas);
      this.resize();
      // drag = pan (or, in the "Riposiziona" tool, the robot's direction); a click without
      // moving = place a point / open a point's menu
      let drag = null;
      this.poseDrag = null;
      const local = (e) => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
      canvas.addEventListener('pointerdown', (e) => {
        canvas.setPointerCapture(e.pointerId);
        drag = { x: e.clientX, y: e.clientY, x0: e.clientX, y0: e.clientY, moved: false };
        if (S.mode === 'pose') { this.poseDrag = { from: this.s2w(...local(e)), to: null }; return; }
        canvas.classList.add('dragging');
      });
      canvas.addEventListener('pointermove', (e) => {
        const [sx, sy] = local(e);
        if (!drag) { canvas.classList.toggle('over-pin', !S.mode && !!this.pinAt(sx, sy)); return; }
        if (Math.hypot(e.clientX - drag.x0, e.clientY - drag.y0) > 5) drag.moved = true;
        if (this.poseDrag) { if (drag.moved) this.poseDrag.to = this.s2w(sx, sy); return; }
        if (!drag.moved) return;
        this.cx -= (e.clientX - drag.x) / this.scale;
        this.cy += (e.clientY - drag.y) / this.scale;
        drag.x = e.clientX; drag.y = e.clientY;
        this.setFollow(false);
      });
      canvas.addEventListener('pointerup', (e) => {
        const d = drag;
        drag = null;
        canvas.classList.remove('dragging');
        if (!d) return;
        if (this.poseDrag) { const pd = this.poseDrag; this.poseDrag = null; finishPose(pd); return; }
        if (!d.moved) onMapClick(...local(e));
      });
      canvas.addEventListener('pointercancel', () => { drag = null; this.poseDrag = null; canvas.classList.remove('dragging'); });
      canvas.addEventListener('wheel', (e) => {
        e.preventDefault();
        const r = canvas.getBoundingClientRect();
        const mx = e.clientX - r.left, my = e.clientY - r.top;
        const [wx, wy] = this.s2w(mx, my);
        this.scale = clamp(this.scale * Math.exp(-e.deltaY * 0.0015), 8, 600);
        if (!this.follow) { this.cx = wx - (mx - this.W / 2) / this.scale; this.cy = wy + (my - this.H / 2) / this.scale; }
      }, { passive: false });
      canvas.addEventListener('dblclick', () => this.setFollow(true));
      requestAnimationFrame(() => this.draw());
    }
    setFollow(on) {
      this.follow = on;
      const b = $('btn-follow');
      b.classList.toggle('on', on); b.setAttribute('aria-pressed', String(on));
    }
    resize() {
      const r = this.c.getBoundingClientRect();
      this.dpr = window.devicePixelRatio || 1;
      this.W = r.width; this.H = r.height;
      this.c.width = Math.max(1, r.width * this.dpr); this.c.height = Math.max(1, r.height * this.dpr);
    }
    w2s(x, y) { return [this.W / 2 + (x - this.cx) * this.scale, this.H / 2 - (y - this.cy) * this.scale]; }
    s2w(sx, sy) { return [this.cx + (sx - this.W / 2) / this.scale, this.cy - (sy - this.H / 2) / this.scale]; }
    center() {
      const p = S.tele && S.tele.pose;
      if (p) { this.cx = p.x; this.cy = p.y; }
    }

    draw() {
      const { ctx } = this;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.fillStyle = '#070a0e'; ctx.fillRect(0, 0, this.W, this.H);
      const t = S.tele, cfg = S.cfg;
      if (this.follow && t) { this.cx += (t.pose.x - this.cx) * 0.15; this.cy += (t.pose.y - this.cy) * 0.15; }
      this.drawGrid();
      const m = S.map;
      if (m) {
        const [sx, sy] = this.w2s(m.x0, m.y0 + m.h * m.res);
        ctx.imageSmoothingEnabled = this.scale * m.res < 2;
        ctx.drawImage(m.bmp, sx, sy, m.w * m.res * this.scale, m.h * m.res * this.scale);
      }
      if (t) this.drawTrail(t.pose);
      if (S.nav.route) this.drawPath(S.nav.route.path, ROUTE_COLOR, 2, [7, 5]);
      if (S.preview) for (const p of S.preview) this.drawPath(p, COLORS.warn, 3, [9, 6]);
      if (t) {
        if (cfg) this.drawBeams(t, cfg);
        if (t.truth) this.drawRobot(t.truth.x, t.truth.y, t.truth.th * DEG, true);
      }
      this.drawWaypoints();
      if (t) this.drawRobot(t.pose.x, t.pose.y, t.pose.th * DEG, false);
      if (this.poseDrag) this.drawPoseDrag(this.poseDrag);
      placePop();
      this.drawScaleBar();
      requestAnimationFrame(() => this.draw());
    }
    drawGrid() {
      const { ctx } = this;
      const step = this.scale > 140 ? 0.5 : this.scale < 22 ? 2 : 1;
      const [x0, y1] = this.s2w(0, 0), [x1, y0] = this.s2w(this.W, this.H);
      ctx.lineWidth = 1;
      for (let x = Math.floor(x0 / step) * step; x <= x1; x += step) {
        const [sx] = this.w2s(x, 0);
        ctx.strokeStyle = Math.abs(x) < 1e-6 ? '#1f2c3a' : '#111821';
        ctx.beginPath(); ctx.moveTo(Math.round(sx) + 0.5, 0); ctx.lineTo(Math.round(sx) + 0.5, this.H); ctx.stroke();
      }
      for (let y = Math.floor(y0 / step) * step; y <= y1; y += step) {
        const [, sy] = this.w2s(0, y);
        ctx.strokeStyle = Math.abs(y) < 1e-6 ? '#1f2c3a' : '#111821';
        ctx.beginPath(); ctx.moveTo(0, Math.round(sy) + 0.5); ctx.lineTo(this.W, Math.round(sy) + 0.5); ctx.stroke();
      }
    }
    drawTrail(pose) {
      const { ctx } = this, tr = S.trail;
      if (tr.length < 2) return;
      ctx.strokeStyle = 'rgba(90,169,255,.55)'; ctx.lineWidth = 2; ctx.lineJoin = 'round';
      ctx.beginPath();
      for (let i = 0; i < tr.length; i += 2) {
        const [sx, sy] = this.w2s(tr[i], tr[i + 1]);
        if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }
      const [px, py] = this.w2s(pose.x, pose.y);
      ctx.lineTo(px, py);
      ctx.stroke();
    }
    drawPath(flat, color, width, dash) {
      if (!flat || flat.length < 4) return;
      const { ctx } = this;
      ctx.save();
      ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.lineJoin = 'round';
      ctx.beginPath();
      for (let i = 0; i < flat.length; i += 2) {
        const [sx, sy] = this.w2s(flat[i], flat[i + 1]);
        if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }
      ctx.stroke();
      ctx.restore();
    }
    pinAt(sx, sy) {
      let best = null, bd = 14;
      for (const wp of S.nav.waypoints) {
        const [px, py] = this.w2s(wp.x, wp.y);
        const d = Math.hypot(px - sx, py - sy);
        if (d < bd) { bd = d; best = wp; }
      }
      return best;
    }
    drawWaypoints() {
      const { ctx } = this;
      const route = S.nav.route, task = S.tele && S.tele.drive.task;
      const goal = task && task.goal;
      ctx.save();
      ctx.font = '600 11px ui-monospace, Menlo, monospace'; ctx.textBaseline = 'middle';
      for (const wp of S.nav.waypoints) {
        const [sx, sy] = this.w2s(wp.x, wp.y);
        if (goal === wp.name && route) {
          const pulse = 14 + 4 * Math.sin(performance.now() / 250);
          ctx.strokeStyle = PIN_COLOR; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(sx, sy, pulse, 0, 2 * Math.PI); ctx.stroke();
        }
        ctx.fillStyle = PIN_COLOR; ctx.strokeStyle = '#0b0f14'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(sx, sy, 9, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
        const short = wp.name.length <= 2;
        ctx.fillStyle = '#0b0f14'; ctx.textAlign = 'center';
        ctx.fillText(short ? wp.name : '•', sx, sy + 0.5);
        if (!short) {
          ctx.textAlign = 'left';
          const w = ctx.measureText(wp.name).width;
          ctx.fillStyle = 'rgba(10,14,20,.8)'; ctx.fillRect(sx + 12, sy - 9, w + 10, 18);
          ctx.fillStyle = PIN_COLOR; ctx.fillText(wp.name, sx + 17, sy + 0.5);
        }
      }
      ctx.restore();
    }
    drawPoseDrag(pd) {
      const { ctx } = this;
      const [fx, fy] = this.w2s(...pd.from);
      ctx.save();
      ctx.strokeStyle = COLORS.robot; ctx.fillStyle = COLORS.robot; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(fx, fy, 6, 0, 2 * Math.PI); ctx.fill();
      if (pd.to) {
        const [tx, ty] = this.w2s(...pd.to);
        const a = Math.atan2(ty - fy, tx - fx);
        ctx.beginPath(); ctx.moveTo(fx, fy); ctx.lineTo(tx, ty); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(tx, ty);
        ctx.lineTo(tx - 12 * Math.cos(a - 0.45), ty - 12 * Math.sin(a - 0.45));
        ctx.lineTo(tx - 12 * Math.cos(a + 0.45), ty - 12 * Math.sin(a + 0.45));
        ctx.closePath(); ctx.fill();
      }
      ctx.restore();
    }
    drawBeams(t, cfg) {
      const { ctx } = this, th = t.pose.th * DEG, half = (cfg.fov_deg || 15) * DEG / 2;
      for (const [name, [mx, my, ma]] of Object.entries(cfg.mounts)) {
        const sxw = t.pose.x + mx * Math.cos(th) - my * Math.sin(th);
        const syw = t.pose.y + mx * Math.sin(th) + my * Math.cos(th);
        const a = th + ma * DEG, d = t.lasers[name];
        const r = d == null ? cfg.max_range_m : d / 100;
        const [sx, sy] = this.w2s(sxw, syw);
        ctx.fillStyle = d == null ? 'rgba(125,139,156,.06)' : 'rgba(63,216,200,.10)';
        ctx.beginPath(); ctx.moveTo(sx, sy);
        for (const da of [-half, half]) {
          const [ex, ey] = this.w2s(sxw + r * Math.cos(a + da), syw + r * Math.sin(a + da));
          ctx.lineTo(ex, ey);
        }
        ctx.closePath(); ctx.fill();
        if (d != null) {
          const [ex, ey] = this.w2s(sxw + r * Math.cos(a), syw + r * Math.sin(a));
          ctx.strokeStyle = 'rgba(63,216,200,.7)'; ctx.lineWidth = 1;
          ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
          ctx.fillStyle = COLORS.accent; ctx.beginPath(); ctx.arc(ex, ey, 3, 0, 2 * Math.PI); ctx.fill();
        }
      }
    }
    drawRobot(x, y, th, ghost) {
      const { ctx } = this, [sx, sy] = this.w2s(x, y), s = this.scale;
      const L = Math.max(0.24 * s, 10), Wd = Math.max(0.18 * s, 8);
      ctx.save(); ctx.translate(sx, sy); ctx.rotate(-th);
      if (ghost) {
        ctx.setLineDash([4, 3]); ctx.strokeStyle = 'rgba(255,255,255,.7)'; ctx.lineWidth = 1.5;
        ctx.strokeRect(-L / 2, -Wd / 2, L, Wd);
      } else {
        ctx.fillStyle = COLORS.robot; ctx.strokeStyle = '#cfe4ff'; ctx.lineWidth = 1;
        ctx.fillRect(-L / 2, -Wd / 2, L, Wd); ctx.strokeRect(-L / 2, -Wd / 2, L, Wd);
        ctx.fillStyle = '#0b0f14';
        ctx.beginPath(); ctx.moveTo(L / 2 - 2, 0); ctx.lineTo(L / 2 - Wd * 0.55, -Wd * 0.3); ctx.lineTo(L / 2 - Wd * 0.55, Wd * 0.3); ctx.closePath(); ctx.fill();
      }
      ctx.restore();
    }
    drawScaleBar() {
      const { ctx } = this;
      const meters = this.scale > 140 ? 0.5 : this.scale < 22 ? 5 : 1;
      const len = meters * this.scale, x = 14, y = this.H - 16;
      ctx.strokeStyle = '#c9d4e0'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(x, y - 5); ctx.lineTo(x, y); ctx.lineTo(x + len, y); ctx.lineTo(x + len, y - 5); ctx.stroke();
      ctx.fillStyle = '#c9d4e0'; ctx.font = '11px ui-monospace, Menlo, monospace'; ctx.textAlign = 'center';
      ctx.fillText(`${meters} m`, x + len / 2, y - 6);
    }
  }
  const mapView = new MapView($('map'));

  // ------------------------------------------------------------------ inputs: keyboard, gamepad, on-screen pad
  const KEYMAP = { ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down', ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right' };
  const keys = new Set();
  const padKeys = new Set();
  let shift = false;

  document.addEventListener('keydown', (e) => {
    if (e.target.closest && e.target.closest('input[type=text], input[type=number], textarea, select')) return;
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    if (e.code === 'Escape') { setMode(null); closePop(); return; }
    shift = e.shiftKey;
    if (e.code === 'Space') { e.preventDefault(); emergencyStop(); return; }
    const k = KEYMAP[e.code];
    if (k) { e.preventDefault(); keys.add(k); return; }
    if (e.repeat) return;
    if (e.code === 'KeyR') action('scan360');
    else if (e.key === '+' || e.code === 'NumpadAdd') bumpLimit(0.1);
    else if (e.key === '-' || e.code === 'NumpadSubtract') bumpLimit(-0.1);
  });
  document.addEventListener('keyup', (e) => {
    shift = e.shiftKey;
    const k = KEYMAP[e.code];
    if (k) keys.delete(k);
  });
  const releaseAll = () => { keys.clear(); padKeys.clear(); document.querySelectorAll('.padbtn.active').forEach((b) => b.classList.remove('active')); };
  window.addEventListener('blur', releaseAll);
  document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll(); });

  document.querySelectorAll('.padbtn').forEach((btn) => {
    const k = btn.dataset.k;
    const off = () => { padKeys.delete(k); btn.classList.remove('active'); };
    btn.addEventListener('pointerdown', (e) => { e.preventDefault(); btn.setPointerCapture(e.pointerId); padKeys.add(k); btn.classList.add('active'); });
    btn.addEventListener('pointerup', off);
    btn.addEventListener('pointercancel', off);
    btn.addEventListener('lostpointercapture', off);
  });

  const deadzone = (v) => (Math.abs(v) < 0.12 ? 0 : Math.sign(v) * (Math.abs(v) - 0.12) / 0.88);
  const expo = (v) => 0.4 * v + 0.6 * v * v * v;
  let gpPrev = [];
  let gpId = null;

  function readGamepad() {
    if (!navigator.getGamepads) return null;
    let pads;
    try { pads = navigator.getGamepads(); } catch (e) { return null; }
    const gp = Array.from(pads || []).find((p) => p && p.connected);
    if (!gp) { gpPrev = []; return null; }
    const val = (i) => (gp.buttons[i] ? gp.buttons[i].value || (gp.buttons[i].pressed ? 1 : 0) : 0);
    const down = (i) => val(i) > 0.5;
    const edge = (i) => down(i) && !gpPrev[i];
    if (edge(1)) emergencyStop();
    if (edge(3)) action('scan360');
    if (edge(4)) bumpLimit(-0.1);
    if (edge(5)) bumpLimit(0.1);
    gpPrev = gp.buttons.map((b) => b.pressed || b.value > 0.5);
    const ax = (i) => gp.axes[i] || 0;
    let th = -deadzone(ax(1));
    const rx = deadzone(ax(2)), lx = deadzone(ax(0));
    let tu = -(Math.abs(rx) > Math.abs(lx) ? rx : lx);
    const rt = val(7), lt = val(6);
    if (rt > 0.05 || lt > 0.05) th = rt - lt;
    if (down(12)) th = 1;
    if (down(13)) th = -1;
    if (down(14)) tu = 0.6;
    if (down(15)) tu = -0.6;
    return { id: gp.id, standard: gp.mapping === 'standard', th: expo(clamp(th, -1, 1)), tu: expo(clamp(tu, -1, 1)) };
  }

  function updateGamepadUi(gp) {
    const el = $('gamepad');
    const id = gp ? gp.id : null;
    if (id === gpId && el.dataset.init) return;
    el.dataset.init = '1';
    gpId = id;
    el.classList.toggle('connected', !!gp);
    if (gp) {
      el.textContent = `Controller: ${gp.id.replace(/\s*\(.*\)\s*/g, ' ').trim()}` + (gp.standard ? '' : ' (mappatura non standard: assi da verificare)');
      toast('Controller collegato');
    } else if (!window.isSecureContext) {
      el.textContent = 'Controller: il browser lo abilita solo su localhost/HTTPS. Apri la GUI con ./robot.sh gui';
    } else {
      el.textContent = 'Controller: nessuno. Collegalo via Bluetooth e premi un tasto.';
    }
  }

  let zeroSends = 0;
  setInterval(() => {
    const gp = readGamepad();
    updateGamepadUi(gp);
    let th = 0, tu = 0, src = null;
    if (gp && (gp.th || gp.tu)) { th = gp.th; tu = gp.tu; src = 'gamepad'; }
    else {
      const k = keys.size ? keys : padKeys;
      if (k.size) {
        th = (k.has('up') ? 1 : 0) - (k.has('down') ? 1 : 0);
        tu = ((k.has('left') ? 1 : 0) - (k.has('right') ? 1 : 0)) * TURN_GAIN_KEYS;
        if (shift) { th *= 0.5; tu *= 0.6; }
        src = keys.size ? 'keyboard' : 'pad';
      }
    }
    if (th || tu) { link.send({ t: 'drive', th, tu, src }); zeroSends = 3; }
    else if (zeroSends > 0) { link.send({ t: 'drive', th: 0, tu: 0, src: 'release' }); zeroSends--; }
    S.local = { th, tu };
    drawStick(th, tu);
  }, 50);

  // ------------------------------------------------------------------ buttons
  const limit = $('limit');
  let limitTouched = 0;
  limit.addEventListener('input', () => {
    $('limit-val').textContent = `${limit.value}%`;
    limitTouched = performance.now();
    link.send({ t: 'limit', v: limit.value / 100 });
  });
  limit.addEventListener('change', () => limit.blur());
  function bumpLimit(d) {
    limit.value = clamp(Math.round(+limit.value + d * 100), 10, 100);
    limit.dispatchEvent(new Event('input'));
  }

  $('btn-stop').addEventListener('click', emergencyStop);
  $('btn-scan').addEventListener('click', () => action('scan360'));
  $('btn-cancel').addEventListener('click', () => action('cancel'));
  $('btn-follow').addEventListener('click', () => mapView.setFollow(!mapView.follow));
  $('btn-center').addEventListener('click', () => mapView.center());
  $('btn-map-pause').addEventListener('click', () => action(S.tele && S.tele.map.enabled ? 'map_pause' : 'map_resume'));
  $('btn-map-save').addEventListener('click', () => action('map_save'));
  $('btn-map-reset').addEventListener('click', () => {
    const n = S.nav.waypoints.length;
    if (confirm('Azzerare la mappa? Il robot tornerà in (0, 0) nella mappa nuova.' + (n ? `\nVerranno cancellati anche i ${n} punti (i piani restano).` : ''))) {
      action('map_reset');
      S.sessionBanner = false;
    }
  });
  $('btn-map-png').addEventListener('click', (e) => { if (!S.map) { e.preventDefault(); toast('La mappa è ancora vuota', 'err'); } });
  $('btn-calib-mag').addEventListener('click', () => {
    if (confirm('Il robot ruoterà su se stesso per 2 giri (circa 25 s).\nMettilo in uno spazio libero, lontano da oggetti metallici.')) action('calib_mag');
  });
  $('btn-calib-gyro').addEventListener('click', () => action('calib_gyro'));
  $('fan').addEventListener('click', (e) => {
    const b = e.target.closest('[data-fan]');
    if (b) action('fan', { mode: b.dataset.fan });
  });
  $('btn-calib-speed').addEventListener('click', () => {
    if (confirm('Metti il robot di fronte a un muro dritto, tra 50 cm e 2.5 m.\nAvanzerà di circa 20 cm e tornerà indietro.')) action('calib_speed');
  });
  $('btn-video').addEventListener('click', () => {
    S.videoOn = !S.videoOn;
    const b = $('btn-video');
    b.classList.toggle('on', S.videoOn); b.setAttribute('aria-pressed', String(S.videoOn));
    link.send({ t: 'video', on: S.videoOn });
  });
  // buttons must not keep focus, otherwise Space would also "click" them
  document.addEventListener('mouseup', (e) => { const b = e.target.closest && e.target.closest('button'); if (b) b.blur(); });

  // ------------------------------------------------------------------ navigation: map tools
  const HINTS = {
    point: 'Clicca sulla mappa dove vuoi il nuovo punto · Esc per annullare',
    pose: 'Premi dove si trova davvero il robot e trascina verso dove guarda · Esc per annullare',
  };
  function setMode(mode) {
    S.mode = mode;
    for (const [id, m] of [['tool-point', 'point'], ['tool-pose', 'pose']]) {
      $(id).classList.toggle('on', mode === m);
      $(id).setAttribute('aria-pressed', String(mode === m));
    }
    const c = $('map');
    c.classList.toggle('adding', mode === 'point');
    c.classList.toggle('posing', mode === 'pose');
    $('map-hint').hidden = !mode;
    $('map-hint').textContent = HINTS[mode] || '';
    if (mode) closePop();
  }
  $('tool-point').addEventListener('click', () => setMode(S.mode === 'point' ? null : 'point'));
  $('tool-pose').addEventListener('click', () => setMode(S.mode === 'pose' ? null : 'pose'));
  $('session-relocate').addEventListener('click', () => setMode('pose'));
  $('session-close').addEventListener('click', () => { S.sessionDismissed = true; S.sessionBanner = false; });

  function onMapClick(sx, sy) {
    if (S.mode === 'point') {
      const [x, y] = mapView.s2w(sx, sy);
      action('wp_add', { x: +x.toFixed(3), y: +y.toFixed(3) });
      setMode(null);
      return;
    }
    const wp = mapView.pinAt(sx, sy);
    if (wp) openPop(wp.name); else closePop();
  }

  function finishPose(pd) {
    setMode(null);
    const pose = S.tele && S.tele.pose;
    const [x, y] = pd.from;
    const th = pd.to ? Math.atan2(pd.to[1] - y, pd.to[0] - x) / DEG : (pose ? pose.th : 0);
    if (confirm(`Il robot è in (${x.toFixed(2)}, ${y.toFixed(2)}) e guarda a ${((th % 360) + 360) % 360 | 0}°?\nLa sua posizione sulla mappa verrà spostata lì.`)) {
      action('set_pose', { x: +x.toFixed(3), y: +y.toFixed(3), th: +th.toFixed(1) });
      S.sessionBanner = false;
    }
  }

  // point menu (popover next to the pin)
  function openPop(name) { S.pop = name; $('wp-pop').hidden = false; placePop(); }
  function closePop() { S.pop = null; $('wp-pop').hidden = true; }
  function placePop() {
    if (!S.pop) return;
    const wp = S.nav.waypoints.find((w) => w.name === S.pop);
    if (!wp) { closePop(); return; }
    const [sx, sy] = mapView.w2s(wp.x, wp.y);
    const pop = $('wp-pop');
    $('wp-pop-name').textContent = wp.name;
    const pose = S.tele && S.tele.pose;
    $('wp-pop-meta').textContent = pose ? `${Math.hypot(wp.x - pose.x, wp.y - pose.y).toFixed(1)} m` : '';
    const W = mapView.W, H = mapView.H, w = pop.offsetWidth, h = pop.offsetHeight;
    pop.style.left = `${clamp(sx + 14, 4, W - w - 4)}px`;
    pop.style.top = `${clamp(sy - h / 2, 4, H - h - 4)}px`;
  }
  $('wp-pop-go').addEventListener('click', () => { const n = S.pop; closePop(); confirmable('goto', { target: n }); });
  $('wp-pop-rename').addEventListener('click', () => { const n = S.pop; closePop(); renamePoint(n); });
  $('wp-pop-delete').addEventListener('click', () => { const n = S.pop; closePop(); deletePoint(n); });

  function renamePoint(name) {
    const nu = prompt(`Nuovo nome per il punto ${name}`, name);
    if (nu && nu.trim() && nu.trim() !== name) action('wp_rename', { name, new: nu.trim() });
  }
  function deletePoint(name) {
    const used = S.nav.plans.filter((p) => p.steps.some((s) => s.target === name)).map((p) => p.name);
    if (confirm(`Eliminare il punto ${name}?` + (used.length ? `\nÈ usato nei piani: ${used.join(', ')}.` : ''))) action('wp_delete', { name });
  }

  // ------------------------------------------------------------------ navigation: risk dialog
  function openRisk(m) {
    $('risk-title').textContent = `${m.title}: attenzione`;
    $('risk-list').replaceChildren(...m.warnings.map((w) => el('li', { text: w })));
    S.preview = m.preview || null;
    const dlg = $('risk');
    dlg.returnValue = '';
    dlg.showModal();
  }
  $('risk').addEventListener('close', () => {
    const go = $('risk').returnValue === 'go';
    S.preview = null;
    if (go && S.pending) action(S.pending.name, { ...S.pending.args, confirm: true });
    S.pending = null;
  });

  // ------------------------------------------------------------------ navigation: panel
  const stepShort = (s) => (s.type === 'goto' ? s.target : s.type === 'wait' ? `${s.seconds} s` : '360°');
  const smallBtn = (text, onclick, cls = '', title) => el('button', { type: 'button', class: `btn small ${cls}`, text, title, 'aria-label': title, onclick });

  let navSig = null, stepNamesSig = null;
  function renderNav() {
    const nav = S.nav;
    // the route changes every few seconds while driving: rebuild the lists only when points
    // or plans change (buttons must not be replaced under the mouse)
    const sig = JSON.stringify([nav.waypoints, nav.plans]);
    if (sig === navSig) return;
    navSig = sig;
    $('wp-empty').hidden = nav.waypoints.length > 0;
    $('wp-count').textContent = nav.waypoints.length ? `${nav.waypoints.length} sulla mappa` : '';
    $('wp-list').replaceChildren(...nav.waypoints.map((wp) => el('li', { 'data-name': wp.name },
      el('span', { class: 'wp-pin-dot' }),
      el('span', { class: 'wp-name', text: wp.name }),
      el('span', { class: 'meta mono wp-dist', text: `(${wp.x.toFixed(1)}, ${wp.y.toFixed(1)})` }),
      smallBtn('Vai', () => confirmable('goto', { target: wp.name }), 'primary'),
      smallBtn('Rinomina', () => renamePoint(wp.name)),
      smallBtn('✕', () => deletePoint(wp.name), 'danger-ghost', `Elimina ${wp.name}`))));
    $('plan-empty').hidden = nav.plans.length > 0;
    $('plan-list').replaceChildren(...nav.plans.map((p) => el('li', { 'data-name': p.name },
      el('span', { class: 'plan-name', text: p.name }),
      el('span', { class: 'meta', text: p.steps.map(stepShort).join(' → ') + (p.repeat ? '  ↻ ripete' : ''), title: p.steps.map(stepShort).join(' → ') }),
      smallBtn('Avvia', () => confirmable('plan_run', { name: p.name }), 'primary'),
      smallBtn('Modifica', () => openEditor(p)),
      smallBtn('✕', () => { if (confirm(`Eliminare il piano ${p.name}?`)) action('plan_delete', { name: p.name }); }, 'danger-ghost', `Elimina ${p.name}`))));
    const names = JSON.stringify(nav.waypoints.map((w) => w.name));
    if (!$('plan-editor').hidden && names !== stepNamesSig) renderSteps();
    updateNavLive();
  }

  // distances and the running goal/plan, refreshed with the telemetry (not every frame)
  function updateNavLive() {
    const pose = S.tele && S.tele.pose, task = S.tele && S.tele.drive.task;
    document.querySelectorAll('#wp-list li').forEach((li) => {
      const wp = S.nav.waypoints.find((w) => w.name === li.dataset.name);
      if (wp && pose) li.querySelector('.wp-dist').textContent = `(${wp.x.toFixed(1)}, ${wp.y.toFixed(1)}) · a ${Math.hypot(wp.x - pose.x, wp.y - pose.y).toFixed(1)} m`;
      li.classList.toggle('active', !!(task && task.goal === li.dataset.name));
    });
    document.querySelectorAll('#plan-list li').forEach((li) => li.classList.toggle('active', !!(task && task.plan === li.dataset.name)));
  }
  setInterval(updateNavLive, 1000);

  // plan editor
  const editor = { steps: [], original: null, runAfterSave: null };
  function openEditor(plan) {
    const names = S.nav.waypoints.map((w) => w.name);
    editor.original = plan ? plan.name : null;
    let n = 1;
    while (S.nav.plans.some((p) => p.name === `Giro ${n}`)) n++;
    $('pe-name').value = plan ? plan.name : `Giro ${n}`;
    $('pe-repeat').checked = plan ? plan.repeat : false;
    if (plan) editor.steps = plan.steps.map((s) => ({ ...s }));
    else if (names.length >= 2) editor.steps = [{ type: 'goto', target: names[0] }, { type: 'wait', seconds: 15 }, { type: 'goto', target: names[1] }, { type: 'goto', target: names[0] }];
    else editor.steps = names.length ? [{ type: 'goto', target: names[0] }] : [];
    $('plan-editor').hidden = false;
    renderSteps();
    $('pe-name').focus();
  }
  function closeEditor() { $('plan-editor').hidden = true; editor.original = null; }
  function renderSteps() {
    const names = S.nav.waypoints.map((w) => w.name);
    stepNamesSig = JSON.stringify(names);
    const last = editor.steps.length - 1;
    const move = (i, d) => { const s = editor.steps.splice(i, 1)[0]; editor.steps.splice(i + d, 0, s); renderSteps(); };
    $('pe-steps').replaceChildren(...editor.steps.map((s, i) => {
      const type = el('select', { 'aria-label': `Passo ${i + 1}: tipo` },
        el('option', { value: 'goto', text: 'Vai a' }), el('option', { value: 'wait', text: 'Attendi' }), el('option', { value: 'scan', text: 'Scansione 360°' }));
      type.value = s.type;
      type.addEventListener('change', () => {
        s.type = type.value;
        if (s.type === 'goto' && !s.target) s.target = names[0] || '';
        if (s.type === 'wait' && !s.seconds) s.seconds = 15;
        renderSteps();
      });
      const row = el('div', { class: 'pe-step' }, type);
      if (s.type === 'goto') {
        const sel = el('select', { 'aria-label': `Passo ${i + 1}: punto` }, ...names.map((n) => el('option', { value: n, text: n })));
        if (s.target && !names.includes(s.target)) sel.append(el('option', { value: s.target, text: `${s.target} (non esiste)` }));
        if (!names.length && !s.target) sel.append(el('option', { value: '', text: 'nessun punto' }));
        sel.value = s.target || '';
        sel.addEventListener('change', () => { s.target = sel.value; });
        row.append(sel);
      } else if (s.type === 'wait') {
        const inp = el('input', { type: 'number', min: '1', max: '3600', step: '1', value: String(s.seconds ?? 15), 'aria-label': `Passo ${i + 1}: secondi` });
        inp.addEventListener('input', () => { s.seconds = +inp.value; });
        row.append(inp, el('span', { class: 'meta', text: 'secondi' }));
      }
      row.append(el('span', { class: 'spacer' }),
        smallBtn('↑', () => move(i, -1), 'ghost', 'Sposta su'),
        smallBtn('↓', () => move(i, 1), 'ghost', 'Sposta giù'),
        smallBtn('✕', () => { editor.steps.splice(i, 1); renderSteps(); }, 'danger-ghost', 'Rimuovi passo'));
      row.querySelectorAll('button')[0].disabled = i === 0;
      row.querySelectorAll('button')[1].disabled = i === last;
      return el('li', {}, row);
    }));
  }
  document.querySelectorAll('[data-add]').forEach((b) => b.addEventListener('click', () => {
    const t = b.dataset.add;
    const names = S.nav.waypoints.map((w) => w.name);
    editor.steps.push(t === 'goto' ? { type: 'goto', target: names[0] || '' } : t === 'wait' ? { type: 'wait', seconds: 15 } : { type: 'scan' });
    renderSteps();
  }));
  function savePlan(run) {
    const name = $('pe-name').value.trim();
    if (!name) { toast('Dai un nome al piano', 'err'); return; }
    if (!editor.steps.length) { toast('Il piano non ha passi', 'err'); return; }
    editor.runAfterSave = run ? name : null;
    action('plan_save', { name, steps: editor.steps, repeat: $('pe-repeat').checked });
  }
  function planSaved() {
    const name = $('pe-name').value.trim();
    if (editor.original && editor.original !== name) action('plan_delete', { name: editor.original });
    const run = editor.runAfterSave;
    editor.runAfterSave = null;
    closeEditor();
    if (run) confirmable('plan_run', { name: run });
  }
  $('plan-new').addEventListener('click', () => openEditor(null));
  $('plan-editor').addEventListener('submit', (e) => { e.preventDefault(); savePlan(true); });
  $('pe-save').addEventListener('click', () => savePlan(false));
  $('pe-cancel').addEventListener('click', closeEditor);

  link.connect();
})();

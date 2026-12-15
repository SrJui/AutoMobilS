const $ = (id) => document.getElementById(id);
const pressed = { w: false, a: false, s: false, d: false };

function post(url, body) {
  return fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {})
  }).catch(() => {});
}

function anyPressed() {
  return Object.values(pressed).some(Boolean);
}

function updateKeyVisuals() {
  document.querySelectorAll('.key').forEach(el =>
    el.classList.toggle('active', !!pressed[el.dataset.key]));
}

function sendControl() {
  const max = parseInt($('speed').value);
  const throttle = (pressed.w === pressed.s) ? 0 : (pressed.w ? max : -max);
  const steering = (pressed.a === pressed.d) ? 0 : (pressed.d ? 100 : -100);
  post('/control', { throttle, steering });
}

function setKey(k, down) {
  if (pressed[k] === down) return;
  pressed[k] = down;
  updateKeyVisuals();
  sendControl();
}

function clearKeys() {
  for (const k in pressed) pressed[k] = false;
  updateKeyVisuals();
}

function releaseAll() {
  const any = anyPressed();
  clearKeys();
  if (any) sendControl();
}

// Mouse/touch on the on-screen keys
document.querySelectorAll('.key').forEach(el => {
  const k = el.dataset.key;
  el.addEventListener('pointerdown', (e) => { e.preventDefault(); el.setPointerCapture(e.pointerId); setKey(k, true); });
  ['pointerup', 'pointercancel'].forEach(ev => el.addEventListener(ev, () => setKey(k, false)));
});

// Keyboard
window.addEventListener('keydown', (e) => {
  const k = e.key.toLowerCase();
  if (k === ' ') { e.preventDefault(); emergencyStop(); return; }  // works from any control
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (k in pressed) setKey(k, true);
});
window.addEventListener('keyup', (e) => {
  const k = e.key.toLowerCase();
  if (k in pressed) setKey(k, false);
});
window.addEventListener('blur', releaseAll);

// Heartbeat every 200 ms while a key is held
setInterval(() => { if (anyPressed()) sendControl(); }, 200);

function updateSettings() {
  post('/settings', {
    steering_channel: parseInt($('steering_channel').value),
    motor_channel: parseInt($('motor_channel').value),
    steering_center_us: parseInt($('steering_center_us').value),
    max_speed: parseInt($('speed').value),
    inverted: $('inverted').checked,
    auto_stop_at_traffic_light: $('auto_stop_at_traffic_light').checked
  });
}

function testCenter() {
  updateSettings();
  post('/control', { throttle: 0, steering: 0 });
}

function startTimedDrive() {
  post('/drive_timed', {
    speed: parseInt($('speed').value),
    duration: parseFloat($('duration').value)
  });
}

function setMode(mode) {
  post('/mode', { mode });
}

function emergencyStop() {
  clearKeys();
  post('/stop');
}

// Status polling
setInterval(() => {
  fetch('/status').then(r => r.json()).then(data => {
    $('status_text').innerText = 'Status: ' + data.status_text;
    $('fps_val').innerText = data.fps;
    $('video_fps_val').innerText = data.video_fps;
    const badge = $('traffic_light_badge');
    badge.className = data.traffic_light_detected ? 'badge badge-warn' : 'badge badge-ok';
    badge.innerText = data.traffic_light_detected ? '🚦 TRAFFIC LIGHT DETECTED' : 'No traffic light';
    const mode = $('mode_badge');
    mode.className = data.mode === 'self_driving' ? 'badge badge-auto' : 'badge badge-manual';
    mode.innerText = data.mode_label;

    const dist = $('distance_badge');
    if (!data.ultrasonic_enabled) {
      dist.className = 'badge badge-manual'; dist.innerText = 'Distance: off';
    } else if (data.front_distance_cm === null) {
      dist.className = 'badge badge-warn'; dist.innerText = 'Distance: no data';
    } else {
      dist.className = data.obstacle_blocked ? 'badge badge-warn' : 'badge badge-ok';
      dist.innerText = `Distance: ${Math.round(data.front_distance_cm)} cm`;
    }

    const locked = data.lockout_remaining_s > 0;
    $('stop_btn').innerText = locked
      ? `🛑 STOPPED: inputs locked for ${Math.ceil(data.lockout_remaining_s)} s`
      : '🛑 EMERGENCY STOP (Space)';

    // Diagnostics: only shown when something is wrong
    const problems = [];
    const h = data.health;
    if (h && h.under_voltage_now) problems.push('⚡ UNDER-VOLTAGE NOW - power supply too weak');
    else if (h && h.under_voltage_occurred) problems.push('⚡ Under-voltage occurred since boot');
    if (h && h.low_memory) problems.push(`🧠 LOW MEMORY: ${Math.round(h.mem_available_mb)} MB free`);
    if (data.pca_resets > 0) problems.push(`PCA9685 was reset ${data.pca_resets}x (power dip / motor noise)`);
    if (data.i2c_errors > 0) problems.push(`I2C errors: ${data.i2c_errors}`);
    const hb = $('health_text');
    hb.style.display = problems.length ? 'block' : 'none';
    hb.className = (h && h.under_voltage_now) ? 'status-box health-box bad' : 'status-box health-box';
    hb.innerText = problems.join(' | ') + (h && h.cpu_temp_c ? ` | CPU ${h.cpu_temp_c.toFixed(0)} °C` : '');
  }).catch(() => {});
}, 300);

updateSettings();  // push the UI values to the server on page load

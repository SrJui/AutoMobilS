#!/usr/bin/env python3
"""RC-Car WASD-Cockpit: Flask-Weboberfläche, PCA9685-Ansteuerung, YOLOv4-tiny Ampelerkennung.

Start:  python3 rc_cockpit.py   ->   http://<PI-IP>:5000
Benötigt im Arbeitsverzeichnis: yolov4-tiny.cfg, yolov4-tiny.weights
"""
import threading
import time

import board
import busio
import cv2
import numpy as np
from adafruit_pca9685 import PCA9685
from flask import Flask, Response, jsonify, render_template_string, request

# ==========================================
# KONFIGURATION
# ==========================================
PWM_FREQUENZ = 50                 # Hz, Standard für RC-Servos & ESCs
PERIODE_US = 1_000_000 / PWM_FREQUENZ
NEUTRAL_US = 1500
LENKUNG_AUSSCHLAG_US = 350        # max. Weg links/rechts von der Mitte
LENKUNG_RICHTUNG = -1             # -1: D (rechts) senkt den Puls; +1: D erhöht den Puls
MOTOR_AUSSCHLAG_US = 500
HEARTBEAT_TIMEOUT_S = 0.5         # WASD-Stopp, wenn der Browser so lange nichts sendet
SERVO_RUHE_NACH_S = 0.5           # Lenksignal abschalten, damit das Servo nicht brummt

YOLO_CFG = "yolov4-tiny.cfg"
YOLO_WEIGHTS = "yolov4-tiny.weights"
YOLO_EINGABE = (320, 320)
KONFIDENZ_MIN = 0.35
NMS_SCHWELLE = 0.45
KAMERA_AUFLOESUNG = (320, 240)

KLASSEN = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]

cv2.setUseOptimized(True)
cv2.setNumThreads(4)  # Pi 3 B+: 4 Kerne

app = Flask(__name__)

# ==========================================
# HARDWARE & ZUSTAND
# ==========================================
i2c = busio.I2C(board.SCL, board.SDA)
pca = PCA9685(i2c)
pca.frequency = PWM_FREQUENZ

lock = threading.RLock()  # schützt state UND Hardwarezugriffe
servo_timer = None

state = {
    "ampel_erkannt": False,
    "auto_stopp_ampel": True,
    "status_text": "Bereit (ESC scharf auf 1500 µs)",
    "fps": 0.0,
    "auto_fahrt_aktiv": False,
    "lenkung_kanal": 0,
    "motor_kanal": 1,
    "lenkung_prozent": 0,        # -100 (links) .. +100 (rechts)
    "lenkung_mitte_us": 1500,
    "gas_prozent": 0,            # -100 (rückwärts) .. +100 (vorwärts)
    "max_speed": 40,             # Limit in %
    "invertiert": True,          # True: vorwärts = Puls < 1500 µs
    "letzter_heartbeat": time.time(),
}


def clamp(wert, lo, hi):
    return max(lo, min(hi, wert))


def set_puls_us(kanal, mikrosekunden):
    """Sendet einen RC-Puls in µs; <= 0 schaltet den Kanal ab."""
    if mikrosekunden <= 0:
        pca.channels[kanal].duty_cycle = 0
    else:
        pca.channels[kanal].duty_cycle = int(mikrosekunden / PERIODE_US * 65535)


def berechne_lenkung_puls():
    mitte = clamp(int(state["lenkung_mitte_us"]), 1100, 1900)
    prozent = clamp(int(state["lenkung_prozent"]), -100, 100)
    puls = mitte + LENKUNG_RICHTUNG * prozent / 100.0 * LENKUNG_AUSSCHLAG_US
    return clamp(int(puls), 1000, 2000)


def berechne_motor_puls(gas_prozent):
    gas = clamp(int(gas_prozent), -100, 100)
    if gas == 0:
        return NEUTRAL_US
    faktor = -1 if state["invertiert"] else 1
    return clamp(int(NEUTRAL_US + faktor * gas / 100.0 * MOTOR_AUSSCHLAG_US), 1000, 2000)


def _servo_timer_abbrechen():
    global servo_timer
    if servo_timer is not None:
        servo_timer.cancel()
        servo_timer = None


def servo_ruhezustand():
    """Lenksignal abschalten, sobald nichts mehr bewegt wird (ESC bleibt auf Neutral)."""
    with lock:
        if (state["lenkung_prozent"] == 0 and state["gas_prozent"] == 0
                and not state["auto_fahrt_aktiv"]):
            set_puls_us(state["lenkung_kanal"], 0)


def wende_steuerung_an():
    """Überträgt gas_prozent / lenkung_prozent auf den PCA9685."""
    global servo_timer
    with lock:
        # Ampel-Notbremse: Vorwärts sperren
        if state["auto_stopp_ampel"] and state["ampel_erkannt"] and state["gas_prozent"] > 0:
            state["gas_prozent"] = 0
            state["status_text"] = "⚠️ AMPEL ERKANNT -> Vorwärts gesperrt!"

        state["gas_prozent"] = clamp(state["gas_prozent"], -state["max_speed"], state["max_speed"])
        m_puls = berechne_motor_puls(state["gas_prozent"])
        l_puls = berechne_lenkung_puls()
        set_puls_us(state["motor_kanal"], m_puls)
        set_puls_us(state["lenkung_kanal"], l_puls)

        if state["gas_prozent"] != 0 or state["lenkung_prozent"] != 0:
            state["status_text"] = (f"Gas: {state['gas_prozent']}% ({m_puls}µs) | "
                                    f"Lenk: {state['lenkung_prozent']}% ({l_puls}µs)")

        _servo_timer_abbrechen()
        if (state["lenkung_prozent"] == 0 and state["gas_prozent"] == 0
                and not state["auto_fahrt_aktiv"]):
            servo_timer = threading.Timer(SERVO_RUHE_NACH_S, servo_ruhezustand)
            servo_timer.daemon = True
            servo_timer.start()


def not_aus(text="🛑 NOT-AUS! Motor Neutral (1500 µs), Lenkung aus."):
    """Sofortiger Stopp: Motor Neutral, Lenkung aus."""
    with lock:
        _servo_timer_abbrechen()
        state["auto_fahrt_aktiv"] = False
        state["gas_prozent"] = 0
        state["lenkung_prozent"] = 0
        set_puls_us(state["motor_kanal"], NEUTRAL_US)
        set_puls_us(state["lenkung_kanal"], 0)
        state["status_text"] = text


def watchdog_loop():
    """Stoppt das Auto, wenn im WASD-Modus keine Heartbeats vom Browser mehr kommen."""
    while True:
        time.sleep(0.1)
        with lock:
            bewegt = state["gas_prozent"] != 0 or state["lenkung_prozent"] != 0
            if (not state["auto_fahrt_aktiv"] and bewegt
                    and time.time() - state["letzter_heartbeat"] > HEARTBEAT_TIMEOUT_S):
                state["gas_prozent"] = 0
                state["lenkung_prozent"] = 0
                wende_steuerung_an()
                state["status_text"] = "Auto-Stopp (Taste losgelassen / Timeout)"


def zeit_fahrt(geschwindigkeit, sekunden):
    """Fährt für eine feste Zeit vorwärts (Button-Modus)."""
    with lock:
        if state["auto_fahrt_aktiv"]:
            return
        state["auto_fahrt_aktiv"] = True
        _servo_timer_abbrechen()

    ende_text = "Zeitfahrt beendet (Neutral 1500 µs)"
    ende = time.time() + sekunden
    while time.time() < ende:
        with lock:
            if not state["auto_fahrt_aktiv"]:
                return  # Not-Aus hat bereits alles erledigt
            if state["auto_stopp_ampel"] and state["ampel_erkannt"]:
                ende_text = "⚠️ AMPEL -> Automatischer Stopp!"
                break
            state["gas_prozent"] = geschwindigkeit
            wende_steuerung_an()
        time.sleep(0.05)

    with lock:
        if state["auto_fahrt_aktiv"]:
            state["auto_fahrt_aktiv"] = False
            state["gas_prozent"] = 0
            wende_steuerung_an()
            state["status_text"] = ende_text


# ESC beim Start auf Neutral scharfschalten
set_puls_us(state["motor_kanal"], NEUTRAL_US)
set_puls_us(state["lenkung_kanal"], 0)
threading.Thread(target=watchdog_loop, daemon=True).start()


# ==========================================
# KAMERA & YOLOv4-TINY
# ==========================================
class KameraStream:
    """Liest Frames in einem eigenen Thread, damit immer das neueste Bild vorliegt."""

    def __init__(self, src=0):
        self.cap = cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, KAMERA_AUFLOESUNG[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, KAMERA_AUFLOESUNG[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ret, self.frame = self.cap.read()
        self.running = True
        threading.Thread(target=self._update, daemon=True).start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                self.ret, self.frame = ret, frame
            else:
                time.sleep(0.02)

    def read(self):
        frame = self.frame
        return self.ret, (frame.copy() if frame is not None else None)

    def stop(self):
        self.running = False
        self.cap.release()


print("[INIT] Lade YOLOv4-tiny...")
net = cv2.dnn.readNetFromDarknet(YOLO_CFG, YOLO_WEIGHTS)
net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
_layer_names = net.getLayerNames()
output_layers = [_layer_names[i - 1] for i in net.getUnconnectedOutLayers().flatten()]

cam = KameraStream(0)
time.sleep(1.0)

# Neuestes annotiertes JPEG; die Erkennung läuft nur EINMAL, egal wie viele Browser zusehen.
frame_cond = threading.Condition()
latest_jpeg = None
frame_nr = 0


def erkenne(frame):
    """Führt YOLO aus, zeichnet Boxen ins Bild und gibt zurück, ob eine Ampel erkannt wurde."""
    hoehe, breite = frame.shape[:2]
    blob = cv2.dnn.blobFromImage(frame, 1 / 255.0, YOLO_EINGABE, swapRB=True, crop=False)
    net.setInput(blob)
    outs = net.forward(output_layers)

    boxen, scores, klassen = [], [], []
    for out in outs:
        konf = np.max(out[:, 5:], axis=1)
        maske = konf >= KONFIDENZ_MIN
        treffer = out[maske]
        for det, score, cid in zip(treffer, konf[maske], np.argmax(treffer[:, 5:], axis=1)):
            w, h = int(det[2] * breite), int(det[3] * hoehe)
            boxen.append([int(det[0] * breite - w / 2), int(det[1] * hoehe - h / 2), w, h])
            scores.append(float(score))
            klassen.append(int(cid))

    ampel = False
    indices = cv2.dnn.NMSBoxes(boxen, scores, KONFIDENZ_MIN, NMS_SCHWELLE)
    for i in np.array(indices).flatten():
        name = KLASSEN[klassen[i]]
        x, y, w, h = boxen[i]
        ist_ampel = name == "traffic light"
        ampel = ampel or ist_ampel
        farbe = (0, 0, 255) if ist_ampel else (0, 255, 0)
        cv2.rectangle(frame, (x, y), (x + w, y + h), farbe, 2)
        cv2.putText(frame, f"{name} {int(scores[i] * 100)}%", (x, max(y - 5, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, farbe, 2)
    return ampel


def erkennungs_loop():
    global latest_jpeg, frame_nr
    while True:
        start = time.time()
        ok, frame = cam.read()
        if not ok or frame is None:
            time.sleep(0.02)
            continue

        ampel = erkenne(frame)
        fps = 1.0 / max(time.time() - start, 1e-6)
        state["ampel_erkannt"] = ampel
        state["fps"] = round(fps, 1)

        cv2.putText(frame, f"FPS: {fps:.1f}", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if ok:
            with frame_cond:
                latest_jpeg = buf.tobytes()
                frame_nr += 1
                frame_cond.notify_all()


threading.Thread(target=erkennungs_loop, daemon=True).start()


def mjpeg_stream():
    letzte = 0
    while True:
        with frame_cond:
            frame_cond.wait_for(lambda: frame_nr != letzte, timeout=2.0)
            if frame_nr == letzte:
                continue
            letzte, jpeg = frame_nr, latest_jpeg
        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"


# ==========================================
# WEB-OBERFLÄCHE
# ==========================================
HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="de">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
  <title>RC-Car WASD Cockpit</title>
  <style>
    body { background: #121417; color: #e9ecef; font-family: -apple-system, sans-serif; margin: 0; padding: 14px; user-select: none; -webkit-user-select: none; }
    .container { max-width: 1000px; margin: 0 auto; display: grid; grid-template-columns: 1.1fr 0.9fr; gap: 14px; }
    @media (max-width: 768px) { .container { grid-template-columns: 1fr; } }
    .card { background: #1e2126; border-radius: 12px; padding: 14px; }
    h2 { margin-top: 0; font-size: 1rem; color: #adb5bd; border-bottom: 1px solid #2c3036; padding-bottom: 6px; }
    img { width: 100%; border-radius: 8px; background: #000; display: block; }
    .row { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; gap: 8px; }
    input[type=range] { width: 100%; accent-color: #3b82f6; }
    select, input[type=number] { background: #141619; color: #fff; border: 1px solid #374151; border-radius: 6px; padding: 6px; font-size: 0.9rem; }
    .btn { width: 100%; padding: 11px; border: none; border-radius: 8px; font-size: 0.95rem; font-weight: 600; cursor: pointer; margin-bottom: 8px; }
    .btn-small { width: auto; padding: 6px 10px; font-size: 0.85rem; margin-bottom: 0; background: #374151; color: #fff; }
    .btn-go { background: #10b981; color: #fff; }
    .btn-stop { background: #ef4444; color: #fff; font-size: 1.05rem; padding: 14px; }
    .status-box { background: #141619; padding: 10px; border-radius: 8px; font-family: monospace; font-size: 0.85rem; border-left: 4px solid #3b82f6; margin-top: 8px; }
    .badge { padding: 3px 8px; border-radius: 6px; font-size: 0.8rem; font-weight: bold; }
    .badge-ok { background: #065f46; color: #a7f3d0; }
    .badge-warn { background: #991b1b; color: #fecaca; }
    .wasd-grid { display: grid; grid-template-columns: repeat(3, 64px); gap: 8px; justify-content: center; margin: 12px 0; }
    .key { height: 56px; background: #2c3036; border: 2px solid #495057; border-radius: 10px; display: flex; flex-direction: column; align-items: center; justify-content: center; font-weight: bold; font-size: 1.1rem; cursor: pointer; transition: 0.08s; touch-action: none; }
    .key small { font-size: 0.65rem; color: #adb5bd; font-weight: normal; }
    .key.active { background: #3b82f6; border-color: #93c5fd; color: #fff; transform: scale(0.95); }
  </style>
</head>
<body>
  <div class="container">
    <div class="card">
      <h2>Live-Kamera &amp; YOLOv4-tiny</h2>
      <img src="/video_feed" alt="Kamera Stream">
      <div class="row" style="margin-top: 10px;">
        <span>FPS: <strong id="fps_val">0.0</strong></span>
        <span id="ampel_badge" class="badge badge-ok">Keine Ampel</span>
      </div>

      <h2 style="margin-top: 16px;">WASD Echtzeit-Steuerung</h2>
      <div class="wasd-grid">
        <div></div><div class="key" data-key="w">W<small>Vor</small></div><div></div>
        <div class="key" data-key="a">A<small>Links</small></div>
        <div class="key" data-key="s">S<small>Zurück</small></div>
        <div class="key" data-key="d">D<small>Rechts</small></div>
      </div>
      <div style="text-align:center; font-size:0.8rem; color:#adb5bd;">Tasten gedrückt halten (Leertaste = Not-Aus)</div>
    </div>

    <div class="card">
      <h2>Einstellungen &amp; Kalibrierung</h2>
      <div class="row">
        <span>Lenk-Kanal:
          <select id="lenk_ch" onchange="updateSettings()">
            <option value="0" selected>0</option><option value="1">1</option><option value="2">2</option><option value="3">3</option>
          </select>
        </span>
        <span>Motor-Kanal:
          <select id="mot_ch" onchange="updateSettings()">
            <option value="0">0</option><option value="1" selected>1</option><option value="2">2</option><option value="3">3</option>
          </select>
        </span>
      </div>

      <div class="row">
        <span>Lenk-Mitte (µs):</span>
        <div>
          <input type="number" id="mitte_us" min="1100" max="1900" step="10" value="1500" style="width:75px;" onchange="updateSettings()">
          <button class="btn btn-small" onclick="testMitte()">Test</button>
        </div>
      </div>

      <div class="row">
        <span>Max. Geschwindigkeit:</span>
        <span><strong id="speed_out">40</strong> %</span>
      </div>
      <input type="range" id="speed" min="15" max="100" value="40" oninput="document.getElementById('speed_out').innerText=this.value; updateSettings()">

      <div style="margin: 10px 0;">
        <label style="display:block; margin-bottom:6px;"><input type="checkbox" id="invert" checked onchange="updateSettings()"> Vorwärts invertiert (&lt; 1500 µs)</label>
        <label style="display:block;"><input type="checkbox" id="auto_ampel" checked onchange="updateSettings()"> Auto-Stopp bei Ampel</label>
      </div>

      <h2>Zeitgesteuerte Fahrt</h2>
      <div class="row">
        <span>Fahrzeit:</span>
        <span><strong id="time_out">2.0</strong> Sek.</span>
      </div>
      <input type="range" id="duration" min="0.5" max="10.0" step="0.5" value="2.0" oninput="document.getElementById('time_out').innerText=parseFloat(this.value).toFixed(1)">
      <button class="btn btn-go" style="margin-top:8px;" onclick="startZeitFahrt()">▶ Für eingestellte Zeit vorwärts</button>

      <button class="btn btn-stop" onclick="notAus()">🛑 NOT-AUS (Leertaste)</button>
      <div class="status-box" id="status_text">Status: Bereit</div>
    </div>
  </div>

  <script>
    const $ = (id) => document.getElementById(id);
    const pressed = { w: false, a: false, s: false, d: false };

    function post(url, body) {
      return fetch(url, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body || {})
      }).catch(() => {});
    }

    function updateKeyVisuals() {
      document.querySelectorAll('.key').forEach(el =>
        el.classList.toggle('active', !!pressed[el.dataset.key]));
    }

    function sendControl() {
      const max = parseInt($('speed').value);
      const gas = (pressed.w === pressed.s) ? 0 : (pressed.w ? max : -max);
      const lenkung = (pressed.a === pressed.d) ? 0 : (pressed.d ? 100 : -100);
      post('/control', { gas, lenkung });
    }

    function setKey(k, down) {
      if (pressed[k] === down) return;
      pressed[k] = down;
      updateKeyVisuals();
      sendControl();
    }

    function releaseAll() {
      const any = Object.values(pressed).some(Boolean);
      for (const k in pressed) pressed[k] = false;
      updateKeyVisuals();
      if (any) sendControl();
    }

    // Maus/Touch auf den virtuellen Tasten
    document.querySelectorAll('.key').forEach(el => {
      const k = el.dataset.key;
      el.addEventListener('pointerdown', (e) => { e.preventDefault(); el.setPointerCapture(e.pointerId); setKey(k, true); });
      ['pointerup', 'pointercancel'].forEach(ev => el.addEventListener(ev, () => setKey(k, false)));
    });

    // Tastatur
    window.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
      const k = e.key.toLowerCase();
      if (k === ' ') { e.preventDefault(); notAus(); return; }
      if (k in pressed) setKey(k, true);
    });
    window.addEventListener('keyup', (e) => {
      const k = e.key.toLowerCase();
      if (k in pressed) setKey(k, false);
    });
    window.addEventListener('blur', releaseAll);

    // Heartbeat alle 200 ms, solange eine Taste gedrückt ist
    setInterval(() => { if (Object.values(pressed).some(Boolean)) sendControl(); }, 200);

    function updateSettings() {
      post('/settings', {
        lenkung_kanal: parseInt($('lenk_ch').value),
        motor_kanal: parseInt($('mot_ch').value),
        mitte_us: parseInt($('mitte_us').value),
        max_speed: parseInt($('speed').value),
        invertiert: $('invert').checked,
        auto_ampel: $('auto_ampel').checked
      });
    }

    function testMitte() {
      updateSettings();
      post('/control', { gas: 0, lenkung: 0 });
    }

    function startZeitFahrt() {
      post('/drive_timed', {
        speed: parseInt($('speed').value),
        duration: parseFloat($('duration').value)
      });
    }

    function notAus() {
      releaseAllSilent();
      post('/stop');
    }
    function releaseAllSilent() {
      for (const k in pressed) pressed[k] = false;
      updateKeyVisuals();
    }

    setInterval(() => {
      fetch('/status').then(r => r.json()).then(data => {
        $('status_text').innerText = 'Status: ' + data.status_text;
        $('fps_val').innerText = data.fps;
        const badge = $('ampel_badge');
        badge.className = data.ampel_erkannt ? 'badge badge-warn' : 'badge badge-ok';
        badge.innerText = data.ampel_erkannt ? '🚦 AMPEL ERKANNT' : 'Keine Ampel';
      }).catch(() => {});
    }, 300);

    updateSettings();  // UI-Werte beim Laden an den Server übertragen
  </script>
</body>
</html>
"""


# ==========================================
# ROUTEN
# ==========================================
def json_body():
    return request.get_json(silent=True) or {}


@app.route("/")
def index():
    return render_template_string(HTML_TEMPLATE)


@app.route("/video_feed")
def video_feed():
    return Response(mjpeg_stream(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/control", methods=["POST"])
def control():
    data = json_body()
    with lock:
        state["letzter_heartbeat"] = time.time()
        if not state["auto_fahrt_aktiv"]:
            state["gas_prozent"] = clamp(int(data.get("gas", 0)), -100, 100)
            state["lenkung_prozent"] = clamp(int(data.get("lenkung", 0)), -100, 100)
            wende_steuerung_an()
    return jsonify(ok=True)


@app.route("/settings", methods=["POST"])
def settings():
    data = json_body()
    with lock:
        neu_l = clamp(int(data.get("lenkung_kanal", state["lenkung_kanal"])), 0, 15)
        neu_m = clamp(int(data.get("motor_kanal", state["motor_kanal"])), 0, 15)
        if neu_l == neu_m:
            return jsonify(ok=False, fehler="Lenk- und Motor-Kanal müssen verschieden sein"), 400

        # Kanalwechsel: alte Kanäle abschalten, Motor am neuen Kanal auf Neutral
        if (neu_l, neu_m) != (state["lenkung_kanal"], state["motor_kanal"]):
            not_aus("Kanäle geändert -> Neutral")
            set_puls_us(state["lenkung_kanal"], 0)
            set_puls_us(state["motor_kanal"], 0)
            state["lenkung_kanal"], state["motor_kanal"] = neu_l, neu_m
            set_puls_us(neu_m, NEUTRAL_US)

        state["lenkung_mitte_us"] = clamp(int(data.get("mitte_us", state["lenkung_mitte_us"])), 1100, 1900)
        state["max_speed"] = clamp(int(data.get("max_speed", state["max_speed"])), 15, 100)
        state["invertiert"] = bool(data.get("invertiert", state["invertiert"]))
        state["auto_stopp_ampel"] = bool(data.get("auto_ampel", state["auto_stopp_ampel"]))
    return jsonify(ok=True)


@app.route("/drive_timed", methods=["POST"])
def drive_timed():
    data = json_body()
    with lock:
        if state["auto_fahrt_aktiv"]:
            return jsonify(ok=False, fehler="Zeitfahrt läuft bereits"), 409
        speed = clamp(int(data.get("speed", state["max_speed"])), 0, state["max_speed"])
        dauer = clamp(float(data.get("duration", 2.0)), 0.5, 10.0)
    threading.Thread(target=zeit_fahrt, args=(speed, dauer), daemon=True).start()
    return jsonify(ok=True)


@app.route("/stop", methods=["POST"])
def stop():
    not_aus()
    return jsonify(ok=True)


@app.route("/status")
def status():
    with lock:
        return jsonify(state)


# ==========================================
# START
# ==========================================
if __name__ == "__main__":
    print("[READY] WASD RC-Cockpit läuft! Öffne http://<DEINE-PI-IP>:5000")
    try:
        app.run(host="0.0.0.0", port=5000, threaded=True, use_reloader=False)
    finally:
        not_aus()
        cam.stop()
        pca.deinit()

"""
Gazebo Motor Control UI
========================
Serves a web UI with motor sliders and publishes to Gazebo in real-time.

Install:
    pip install flask gz-transport13 gz-msgs10
    # or for Garden: pip install flask gz-transport12 gz-msgs9

Run:
    python motor_ui_server.py
    # Opens http://localhost:5000 automatically
"""

import sys
import time
import threading
import importlib
import webbrowser
from flask import Flask, request, jsonify

app = Flask(__name__)

# ── Shared state ──────────────────────────────────────────────────────────────

_speeds = [0.0, 0.0, 0.0, 0.0]   # [M1, M2, M3, M4] rad/s
_lock   = threading.Lock()
_pub    = None
_Actuators = None

TOPIC   = "/my_drone/command/motor_speed"
PUB_HZ  = 50

# ── Gazebo transport ──────────────────────────────────────────────────────────

def _init_gz():
    global _pub, _Actuators
    transport_mods = ["gz.transport13","gz.transport12","gz.transport11","gz.transport"]
    msgs_mods      = ["gz.msgs10.actuators_pb2","gz.msgs9.actuators_pb2",
                      "gz.msgs8.actuators_pb2","gz.msgs.actuators_pb2"]

    Node = None
    for m in transport_mods:
        try:
            mod  = importlib.import_module(m)
            Node = mod.Node
            print(f"[gz] transport: {m}")
            break
        except (ImportError, AttributeError):
            continue

    for m in msgs_mods:
        try:
            mod        = importlib.import_module(m)
            _Actuators = mod.Actuators
            print(f"[gz] msgs:      {m}")
            break
        except (ImportError, AttributeError):
            continue

    if Node and _Actuators:
        node = Node()
        _pub = node.advertise(TOPIC, _Actuators)
        time.sleep(0.15)
        print(f"[gz] Advertising on {TOPIC}")
        return True

    print("[gz] WARNING: Python bindings not found — using subprocess fallback (gz CLI)")
    return False

_gz_available = False

def _publish_loop():
    import subprocess
    interval = 1.0 / PUB_HZ
    while True:
        t0 = time.perf_counter()
        with _lock:
            s = list(_speeds)

        if _gz_available and _pub and _Actuators:
            msg = _Actuators()
            msg.velocity[:] = s
            _pub.publish(msg)
        else:
            # subprocess fallback
            vel_str = ", ".join(str(v) for v in s)
            subprocess.Popen(
                ["gz","topic","-t",TOPIC,"-m","gz.msgs.Actuators",
                 "-p", f"velocity: [{vel_str}]"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )

        elapsed = time.perf_counter() - t0
        time.sleep(max(0, interval - elapsed))

# ── HTTP API ──────────────────────────────────────────────────────────────────

@app.route("/speeds", methods=["POST"])
def set_speeds():
    data = request.get_json(force=True)
    new_speeds = data.get("speeds", [0,0,0,0])
    if len(new_speeds) == 4:
        with _lock:
            for i in range(4):
                _speeds[i] = max(0.0, min(2000.0, float(new_speeds[i])))
    return jsonify(ok=True)

@app.route("/speeds", methods=["GET"])
def get_speeds():
    with _lock:
        return jsonify(speeds=list(_speeds))

@app.route("/")
def index():
    return HTML_UI

# ── Embedded UI ───────────────────────────────────────────────────────────────

HTML_UI = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Motor Control</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@300;400;500;700&family=Syne:wght@400;700;800&display=swap" rel="stylesheet">
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }

  :root {
    --bg:       #080c10;
    --surface:  #0d1117;
    --surface2: #141b24;
    --border:   #1e2d3d;
    --amber:    #f97316;
    --amber-dim:#7c3a0e;
    --amber-glow: rgba(249,115,22,0.15);
    --teal:     #14b8a6;
    --teal-dim: #0d6b63;
    --text:     #c9d1d9;
    --text-dim: #4a5568;
    --mono:     'JetBrains Mono', monospace;
    --display:  'Syne', sans-serif;
  }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: var(--mono);
    min-height: 100vh;
    display: flex;
    flex-direction: column;
    align-items: center;
    padding: 32px 16px 48px;
    background-image:
      linear-gradient(rgba(30,45,61,0.3) 1px, transparent 1px),
      linear-gradient(90deg, rgba(30,45,61,0.3) 1px, transparent 1px);
    background-size: 40px 40px;
  }

  header {
    width: 100%;
    max-width: 680px;
    display: flex;
    align-items: baseline;
    justify-content: space-between;
    margin-bottom: 32px;
    border-bottom: 1px solid var(--border);
    padding-bottom: 16px;
  }

  .title {
    font-family: var(--display);
    font-size: 22px;
    font-weight: 800;
    letter-spacing: -0.02em;
    color: #fff;
  }
  .title span { color: var(--amber); }

  .status {
    font-size: 10px;
    letter-spacing: 0.12em;
    text-transform: uppercase;
    display: flex;
    align-items: center;
    gap: 6px;
    color: var(--text-dim);
  }
  .status-dot {
    width: 7px; height: 7px; border-radius: 50%;
    background: var(--text-dim);
    transition: background 0.3s;
  }
  .status-dot.live { background: #22c55e; box-shadow: 0 0 6px #22c55e; }
  .status-dot.error { background: #ef4444; }

  .panel {
    width: 100%;
    max-width: 680px;
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 24px;
    margin-bottom: 16px;
  }

  .panel-label {
    font-size: 9px;
    letter-spacing: 0.18em;
    text-transform: uppercase;
    color: var(--text-dim);
    margin-bottom: 20px;
    display: flex;
    align-items: center;
    gap: 10px;
  }
  .panel-label::after {
    content: '';
    flex: 1;
    height: 1px;
    background: var(--border);
  }

  /* Master slider */
  .master-wrap {
    display: flex;
    align-items: center;
    gap: 16px;
  }
  .master-label {
    font-size: 11px;
    color: var(--amber);
    font-weight: 500;
    min-width: 72px;
    letter-spacing: 0.06em;
  }
  .master-val {
    font-size: 20px;
    font-weight: 700;
    color: var(--amber);
    min-width: 72px;
    text-align: right;
    letter-spacing: -0.02em;
  }

  /* Motor grid */
  .motors-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 16px;
  }

  .motor-card {
    background: var(--surface2);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 16px;
    position: relative;
    transition: border-color 0.2s;
  }
  .motor-card:hover { border-color: #2e4057; }
  .motor-card.active { border-color: var(--amber-dim); }

  .motor-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    margin-bottom: 14px;
  }
  .motor-id {
    font-family: var(--display);
    font-size: 13px;
    font-weight: 700;
    color: #fff;
    letter-spacing: 0.04em;
  }
  .motor-pos {
    font-size: 9px;
    letter-spacing: 0.1em;
    text-transform: uppercase;
    color: var(--text-dim);
  }
  .motor-readout {
    font-size: 26px;
    font-weight: 700;
    letter-spacing: -0.03em;
    margin-bottom: 12px;
    line-height: 1;
    transition: color 0.2s;
  }
  .motor-unit {
    font-size: 10px;
    font-weight: 300;
    color: var(--text-dim);
    margin-left: 2px;
  }

  /* Vertical bar indicator */
  .bar-bg {
    width: 100%;
    height: 4px;
    background: var(--border);
    border-radius: 2px;
    margin-bottom: 10px;
    overflow: hidden;
  }
  .bar-fill {
    height: 100%;
    border-radius: 2px;
    background: var(--amber);
    transition: width 0.05s linear, background 0.3s;
    width: 0%;
  }

  /* Sliders */
  input[type=range] {
    -webkit-appearance: none;
    appearance: none;
    width: 100%;
    height: 2px;
    background: var(--border);
    border-radius: 2px;
    outline: none;
    cursor: pointer;
  }
  input[type=range]::-webkit-slider-thumb {
    -webkit-appearance: none;
    width: 16px; height: 16px;
    border-radius: 50%;
    background: var(--amber);
    border: 2px solid var(--bg);
    box-shadow: 0 0 8px var(--amber-glow);
    cursor: pointer;
    transition: transform 0.15s, box-shadow 0.15s;
  }
  input[type=range]:hover::-webkit-slider-thumb {
    transform: scale(1.2);
    box-shadow: 0 0 14px rgba(249,115,22,0.4);
  }
  input[type=range]::-moz-range-thumb {
    width: 16px; height: 16px;
    border-radius: 50%;
    background: var(--amber);
    border: 2px solid var(--bg);
    cursor: pointer;
  }

  /* Master slider overrides */
  .master-slider {
    flex: 1;
    height: 3px;
  }
  .master-slider::-webkit-slider-thumb {
    width: 20px; height: 20px;
  }

  /* E-stop */
  .estop-row {
    display: flex;
    gap: 10px;
    margin-top: 6px;
  }
  .btn {
    flex: 1;
    padding: 10px;
    border-radius: 6px;
    border: 1px solid var(--border);
    background: transparent;
    color: var(--text-dim);
    font-family: var(--mono);
    font-size: 11px;
    font-weight: 500;
    letter-spacing: 0.1em;
    text-transform: uppercase;
    cursor: pointer;
    transition: all 0.15s;
  }
  .btn:hover { background: var(--surface2); color: var(--text); }
  .btn.estop {
    color: #ef4444;
    border-color: #3b1212;
    background: rgba(239,68,68,0.05);
  }
  .btn.estop:hover { background: rgba(239,68,68,0.12); border-color: #ef4444; }
  .btn.idle { color: var(--teal); border-color: var(--teal-dim); }
  .btn.idle:hover { background: rgba(20,184,166,0.08); border-color: var(--teal); }

  /* Corner position tags */
  .corner-tag {
    position: absolute;
    top: 8px; right: 10px;
    font-size: 8px;
    color: var(--text-dim);
    letter-spacing: 0.08em;
  }

  /* Drone top-view mini diagram */
  .drone-viz { display: flex; justify-content: center; margin: 12px 0 20px; }
  .drone-viz svg text { font-family: var(--mono); }

  /* Send rate */
  .send-info {
    font-size: 9px;
    color: var(--text-dim);
    text-align: center;
    letter-spacing: 0.1em;
    margin-top: 20px;
  }
</style>
</head>
<body>

<header>
  <div class="title"><span>/</span>motor_control</div>
  <div class="status">
    <div class="status-dot" id="dot"></div>
    <span id="status-text">connecting</span>
  </div>
</header>

<!-- Drone top-view -->
<div style="width:100%;max-width:680px">
  <div class="drone-viz">
    <svg width="160" height="160" viewBox="0 0 160 160">
      <!-- arms -->
      <line x1="80" y1="80" x2="28"  y2="28"  stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="132" y2="28"  stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="28"  y2="132" stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="132" y2="132" stroke="#1e2d3d" stroke-width="3"/>
      <!-- body -->
      <rect x="60" y="60" width="40" height="40" rx="6" fill="#141b24" stroke="#1e2d3d" stroke-width="1"/>
      <!-- forward dot -->
      <circle cx="80" cy="65" r="3" fill="#f97316" opacity="0.8"/>
      <!-- motors -->
      <circle id="viz-m1" cx="28"  cy="28"  r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="viz-m2" cx="132" cy="28"  r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="viz-m3" cx="132" cy="132" r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="viz-m4" cx="28"  cy="132" r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <text x="28"  y="32"  text-anchor="middle" font-size="9" fill="#4a5568">M1</text>
      <text x="132" y="32"  text-anchor="middle" font-size="9" fill="#4a5568">M2</text>
      <text x="132" y="136" text-anchor="middle" font-size="9" fill="#4a5568">M3</text>
      <text x="28"  y="136" text-anchor="middle" font-size="9" fill="#4a5568">M4</text>
    </svg>
  </div>
</div>

<!-- Master -->
<div class="panel">
  <div class="panel-label">Master throttle</div>
  <div class="master-wrap">
    <span class="master-label">ALL MOTORS</span>
    <input type="range" class="master-slider" id="master"
           min="0" max="2000" step="1" value="0">
    <span class="master-val" id="master-val">0</span>
  </div>
</div>

<!-- Motors -->
<div class="panel">
  <div class="panel-label">Individual motors</div>
  <div class="motors-grid">

    <div class="motor-card" id="card-0">
      <div class="corner-tag">FRONT-LEFT</div>
      <div class="motor-header">
        <span class="motor-id">M1</span>
        <span class="motor-pos">CCW</span>
      </div>
      <div class="motor-readout" id="val-0">0<span class="motor-unit">rad/s</span></div>
      <div class="bar-bg"><div class="bar-fill" id="bar-0"></div></div>
      <input type="range" id="slider-0" min="0" max="2000" step="1" value="0">
    </div>

    <div class="motor-card" id="card-1">
      <div class="corner-tag">FRONT-RIGHT</div>
      <div class="motor-header">
        <span class="motor-id">M2</span>
        <span class="motor-pos">CW</span>
      </div>
      <div class="motor-readout" id="val-1">0<span class="motor-unit">rad/s</span></div>
      <div class="bar-bg"><div class="bar-fill" id="bar-1"></div></div>
      <input type="range" id="slider-1" min="0" max="2000" step="1" value="0">
    </div>

    <div class="motor-card" id="card-2">
      <div class="corner-tag">REAR-RIGHT</div>
      <div class="motor-header">
        <span class="motor-id">M3</span>
        <span class="motor-pos">CCW</span>
      </div>
      <div class="motor-readout" id="val-2">0<span class="motor-unit">rad/s</span></div>
      <div class="bar-bg"><div class="bar-fill" id="bar-2"></div></div>
      <input type="range" id="slider-2" min="0" max="2000" step="1" value="0">
    </div>

    <div class="motor-card" id="card-3">
      <div class="corner-tag">REAR-LEFT</div>
      <div class="motor-header">
        <span class="motor-id">M4</span>
        <span class="motor-pos">CW</span>
      </div>
      <div class="motor-readout" id="val-3">0<span class="motor-unit">rad/s</span></div>
      <div class="bar-bg"><div class="bar-fill" id="bar-3"></div></div>
      <input type="range" id="slider-3" min="0" max="2000" step="1" value="0">
    </div>

  </div>
</div>

<!-- Actions -->
<div class="panel">
  <div class="panel-label">Quick actions</div>
  <div class="estop-row">
    <button class="btn estop" onclick="eStop()">E-STOP</button>
    <button class="btn idle"  onclick="setIdle()">IDLE (100)</button>
    <button class="btn"       onclick="setHover()">HOVER (~400)</button>
  </div>
</div>

<div class="send-info" id="send-info">— not connected —</div>

<script>
  const MAX = 2000;
  let speeds = [0, 0, 0, 0];
  let masterLock = false;   // prevent feedback loop
  let sendCount  = 0;
  let lastSendT  = performance.now();

  // viz motor colours keyed to speed
  const vizIds = ['viz-m1','viz-m2','viz-m3','viz-m4'];

  function lerp(a, b, t) { return a + (b - a) * t; }
  function hex(r,g,b) {
    return '#' + [r,g,b].map(v => Math.round(v).toString(16).padStart(2,'0')).join('');
  }
  function speedColor(v) {
    const t = v / MAX;
    // 0 → dim slate, 0.5 → amber, 1.0 → hot white
    if (t < 0.5) {
      const tt = t * 2;
      return hex(lerp(30,249,tt), lerp(45,115,tt), lerp(61,22,tt));
    } else {
      const tt = (t - 0.5) * 2;
      return hex(lerp(249,255,tt), lerp(115,200,tt), lerp(22,100,tt));
    }
  }

  function updateUI(idx, val) {
    const v = Math.round(val);
    const pct = (v / MAX * 100).toFixed(1);
    const col = speedColor(v);

    document.getElementById(`val-${idx}`).innerHTML =
      `${v}<span class="motor-unit">rad/s</span>`;
    document.getElementById(`bar-${idx}`).style.width  = pct + '%';
    document.getElementById(`bar-${idx}`).style.background = col;
    document.getElementById(`slider-${idx}`).value = v;
    document.getElementById(`card-${idx}`).classList.toggle('active', v > 0);

    // viz circle
    const circ = document.getElementById(vizIds[idx]);
    if (v > 0) {
      circ.style.stroke = col;
      circ.style.strokeWidth = '2';
    } else {
      circ.style.stroke = '#1e2d3d';
      circ.style.strokeWidth = '1.5';
    }

    // master val display (average)
    const avg = speeds.reduce((a,b)=>a+b,0)/4;
    document.getElementById('master-val').textContent = Math.round(avg);
    if (!masterLock) document.getElementById('master').value = Math.round(avg);
  }

  // ── Master slider ──
  document.getElementById('master').addEventListener('input', function() {
    masterLock = true;
    const v = parseFloat(this.value);
    document.getElementById('master-val').textContent = Math.round(v);
    for (let i = 0; i < 4; i++) {
      speeds[i] = v;
      updateUI(i, v);
    }
    masterLock = false;
  });

  // ── Individual sliders ──
  for (let i = 0; i < 4; i++) {
    document.getElementById(`slider-${i}`).addEventListener('input', function() {
      speeds[i] = parseFloat(this.value);
      updateUI(i, speeds[i]);
    });
  }

  // ── Quick actions ──
  function eStop() {
    for (let i = 0; i < 4; i++) speeds[i] = 0;
    document.getElementById('master').value = 0;
    for (let i = 0; i < 4; i++) updateUI(i, 0);
  }
  function setIdle() {
    for (let i = 0; i < 4; i++) speeds[i] = 100;
    document.getElementById('master').value = 100;
    for (let i = 0; i < 4; i++) updateUI(i, 100);
  }
  function setHover() {
    for (let i = 0; i < 4; i++) speeds[i] = 400;
    document.getElementById('master').value = 400;
    for (let i = 0; i < 4; i++) updateUI(i, 400);
  }

  // ── Publish loop (20 Hz) ──
  const dot = document.getElementById('dot');
  const statusText = document.getElementById('status-text');
  const sendInfo   = document.getElementById('send-info');

  async function sendSpeeds() {
    try {
      const res = await fetch('/speeds', {
        method: 'POST',
        headers: {'Content-Type':'application/json'},
        body: JSON.stringify({ speeds }),
      });
      if (res.ok) {
        dot.className = 'status-dot live';
        statusText.textContent = 'publishing';
        sendCount++;
        const now = performance.now();
        if (now - lastSendT > 1000) {
          const hz = (sendCount / ((now - lastSendT) / 1000)).toFixed(0);
          sendInfo.textContent = `publishing to ${TOPIC} · ${hz} Hz · gz at 50 Hz`;
          sendCount = 0;
          lastSendT = now;
        }
      }
    } catch(e) {
      dot.className = 'status-dot error';
      statusText.textContent = 'server offline';
    }
  }

  const TOPIC = "/my_drone/command/motor_speed";
  setInterval(sendSpeeds, 50);   // 20 Hz send rate
</script>
</body>
</html>"""

# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    global _gz_available
    _gz_available = _init_gz()

    # Start publish loop in background thread
    t = threading.Thread(target=_publish_loop, daemon=True)
    t.start()

    # Open browser after short delay
    threading.Timer(1.2, lambda: webbrowser.open("http://localhost:5000")).start()

    print("\n  Motor control UI → http://localhost:5000\n")
    app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False)


if __name__ == "__main__":
    main()

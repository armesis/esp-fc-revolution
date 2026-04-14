"""
esp-fc SITL Motor Control — MSP_SET_MOTOR (ID 214)
====================================================
Sends MSP_SET_MOTOR over UDP directly to the esp-fc SITL.
FC must be DISARMED for motor override to work.

How it works (from MspProcessor.cpp:L1324):
  - Command 214 (MSP_SET_MOTOR) writes PWM values into model.state.outputUs[]
  - Mixer.cpp bypasses PID and forwards these values when disarmed
  - The gz bridge then forwards those outputs to Gazebo

Install:
    pip install flask

Run:
    python msp_motor_ui.py
    python msp_motor_ui.py --host 127.0.0.1 --port 14560

Betaflight configurator uses the same mechanism (Motors tab).
"""

import argparse
import socket
import struct
import threading
import time
import webbrowser
from flask import Flask, request, jsonify

app  = Flask(__name__)

# ── Shared state ──────────────────────────────────────────────────────────────

_pwm     = [1000, 1000, 1000, 1000]   # PWM µs  (1000 = off, 2000 = full)
_lock    = threading.Lock()
_udp     = None          # socket, created in main()
_host    = "127.0.0.1"
_port    = 14560
_running = True

PUB_HZ   = 50            # MSP send rate

# ── MSP helpers ───────────────────────────────────────────────────────────────

MSP_SET_MOTOR    = 214   # MspProcessor.cpp L1324
MSP_SET_RAW_RC   = 200   # used to send disarm signal
MSP_STATUS       = 101   # poll arm state

def _msp_packet(cmd: int, payload: bytes = b"") -> bytes:
    """Build a standard MSP v1 request frame:  $ M <  size  cmd  payload  checksum"""
    size = len(payload)
    csum = size ^ cmd
    for b in payload:
        csum ^= b
    return b"$M<" + bytes([size, cmd]) + payload + bytes([csum & 0xFF])


def msp_set_motor(pwm_values: list[int]) -> bytes:
    """
    MSP_SET_MOTOR (214): 8 × uint16 LE, each value in µs (1000–2000).
    esp-fc only uses the first N motors (4 for a quad), rest are ignored.
    """
    vals = (pwm_values + [1000] * 8)[:8]
    payload = struct.pack("<" + "H" * 8, *vals)
    return _msp_packet(MSP_SET_MOTOR, payload)


def msp_disarm() -> bytes:
    """
    MSP_SET_RAW_RC (200): send throttle-low + all AUX channels low → FC disarms.
    Channel order: Roll Pitch Throttle Yaw AUX1..4
    """
    # Roll=1500 Pitch=1500 Throttle=1000 Yaw=1500 AUX1=1000(disarm) …
    channels = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
    payload  = struct.pack("<" + "H" * 8, *channels)
    return _msp_packet(MSP_SET_RAW_RC, payload)


def msp_status_req() -> bytes:
    return _msp_packet(MSP_STATUS)


# ── UDP publish loop ──────────────────────────────────────────────────────────

def _publish_loop():
    interval = 1.0 / PUB_HZ
    while _running:
        t0 = time.perf_counter()

        with _lock:
            pwm = list(_pwm)

        try:
            pkt = msp_set_motor(pwm)
            _udp.sendto(pkt, (_host, _port))
        except OSError:
            pass

        elapsed = time.perf_counter() - t0
        time.sleep(max(0.0, interval - elapsed))


# ── Status poll (arm state) ───────────────────────────────────────────────────

_arm_state   = "unknown"   # "armed" | "disarmed" | "unknown"
_arm_flags   = 0

def _status_poll():
    """Poll MSP_STATUS every 200 ms to read arm flags."""
    global _arm_state, _arm_flags
    _udp.settimeout(0.15)
    while _running:
        try:
            _udp.sendto(msp_status_req(), (_host, _port))
            data, _ = _udp.recvfrom(256)
            # MSP_STATUS response: 2+2+2+4+2 bytes minimal
            # byte[7] after header = armingFlags (uint32 at offset 6 in payload)
            idx = data.find(b"$M>")
            if idx >= 0:
                pl_start = idx + 5          # skip $M> size cmd
                # armingDisableFlags is uint32 at payload offset 6
                if len(data) >= pl_start + 10:
                    flags = struct.unpack_from("<I", data, pl_start + 6)[0]
                    _arm_flags  = flags
                    _arm_state  = "disarmed" if flags != 0 else "armed"
        except (OSError, struct.error):
            pass
        time.sleep(0.2)


# ── HTTP API ──────────────────────────────────────────────────────────────────

@app.route("/pwm", methods=["POST"])
def set_pwm():
    data = request.get_json(force=True)
    vals = data.get("pwm", [1000]*4)
    if len(vals) == 4:
        with _lock:
            for i in range(4):
                _pwm[i] = max(1000, min(2000, int(vals[i])))
    return jsonify(ok=True)

@app.route("/pwm", methods=["GET"])
def get_pwm():
    with _lock:
        return jsonify(pwm=list(_pwm), arm=_arm_state, flags=_arm_flags)

@app.route("/disarm", methods=["POST"])
def do_disarm():
    try:
        for _ in range(10):   # send several times to be sure
            _udp.sendto(msp_disarm(), (_host, _port))
            time.sleep(0.02)
    except OSError:
        pass
    return jsonify(ok=True)

@app.route("/")
def index():
    return HTML_UI

# ── Embedded UI ───────────────────────────────────────────────────────────────

HTML_UI = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>MSP Motor Control</title>
<link href="https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@300;400;500;700&family=Syne:wght@700;800&display=swap" rel="stylesheet">
<style>
  *,*::before,*::after{box-sizing:border-box;margin:0;padding:0}
  :root{
    --bg:#080c10;--surface:#0d1117;--surface2:#141b24;--border:#1e2d3d;
    --amber:#f97316;--amber-dim:#7c3a0e;
    --teal:#14b8a6;--teal-dim:#0d6b63;
    --red:#ef4444;--red-dim:#3b1212;
    --green:#22c55e;
    --text:#c9d1d9;--text-dim:#4a5568;
    --mono:'JetBrains Mono',monospace;
    --display:'Syne',sans-serif;
  }
  body{
    background:var(--bg);color:var(--text);font-family:var(--mono);
    min-height:100vh;display:flex;flex-direction:column;align-items:center;
    padding:28px 16px 48px;
    background-image:
      linear-gradient(rgba(30,45,61,.3) 1px,transparent 1px),
      linear-gradient(90deg,rgba(30,45,61,.3) 1px,transparent 1px);
    background-size:40px 40px;
  }
  header{width:100%;max-width:700px;display:flex;align-items:center;justify-content:space-between;margin-bottom:24px;border-bottom:1px solid var(--border);padding-bottom:14px;}
  .title{font-family:var(--display);font-size:20px;font-weight:800;color:#fff;letter-spacing:-.02em}
  .title span{color:var(--amber)}
  .title sub{font-size:10px;color:var(--text-dim);font-family:var(--mono);font-weight:400;letter-spacing:.1em;margin-left:8px}
  .status-row{display:flex;align-items:center;gap:10px}
  .dot{width:8px;height:8px;border-radius:50%;background:var(--text-dim);transition:background .3s,box-shadow .3s}
  .dot.live{background:var(--green);box-shadow:0 0 7px var(--green)}
  .dot.error{background:var(--red)}
  .arm-badge{font-size:9px;letter-spacing:.14em;text-transform:uppercase;padding:3px 9px;border-radius:99px;border:1px solid var(--border);color:var(--text-dim);transition:all .3s}
  .arm-badge.disarmed{color:var(--teal);border-color:var(--teal-dim);background:rgba(20,184,166,.07)}
  .arm-badge.armed{color:var(--red);border-color:var(--red-dim);background:rgba(239,68,68,.07)}

  .panel{width:100%;max-width:700px;background:var(--surface);border:1px solid var(--border);border-radius:10px;padding:20px;margin-bottom:14px}
  .plabel{font-size:9px;letter-spacing:.18em;text-transform:uppercase;color:var(--text-dim);margin-bottom:16px;display:flex;align-items:center;gap:10px}
  .plabel::after{content:'';flex:1;height:1px;background:var(--border)}

  /* Master */
  .master-wrap{display:flex;align-items:center;gap:14px}
  .master-label{font-size:11px;color:var(--amber);font-weight:500;min-width:80px;letter-spacing:.06em}
  .master-readout{font-size:22px;font-weight:700;color:var(--amber);min-width:56px;text-align:right}
  .master-sub{font-size:9px;color:var(--text-dim);margin-top:2px;text-align:right}

  /* Motor grid */
  .motors-grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
  .mcard{background:var(--surface2);border:1px solid var(--border);border-radius:8px;padding:14px;position:relative;transition:border-color .2s}
  .mcard.active{border-color:var(--amber-dim)}
  .mcard.spinning{border-color:var(--amber)}
  .mhead{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
  .mid-label{font-family:var(--display);font-size:14px;font-weight:700;color:#fff}
  .mdir{font-size:9px;letter-spacing:.1em;text-transform:uppercase;color:var(--text-dim)}
  .mpos-tag{position:absolute;top:8px;right:10px;font-size:8px;color:var(--text-dim);letter-spacing:.08em}
  .mreadout{font-size:26px;font-weight:700;letter-spacing:-.03em;line-height:1;margin-bottom:4px;transition:color .2s}
  .munit{font-size:10px;font-weight:300;color:var(--text-dim);margin-left:2px}
  .mpct{font-size:10px;color:var(--text-dim);margin-bottom:10px}
  .bar-bg{width:100%;height:3px;background:var(--border);border-radius:2px;margin-bottom:10px;overflow:hidden}
  .bar-fill{height:100%;border-radius:2px;transition:width .06s linear,background .3s}

  /* Sliders */
  input[type=range]{-webkit-appearance:none;width:100%;height:2px;background:var(--border);border-radius:2px;outline:none;cursor:pointer}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:15px;height:15px;border-radius:50%;background:var(--amber);border:2px solid var(--bg);box-shadow:0 0 8px rgba(249,115,22,.3);cursor:pointer;transition:transform .15s}
  input[type=range]:hover::-webkit-slider-thumb{transform:scale(1.25)}
  input[type=range]::-moz-range-thumb{width:15px;height:15px;border-radius:50%;background:var(--amber);border:2px solid var(--bg);cursor:pointer}
  .master-slider{height:3px}
  .master-slider::-webkit-slider-thumb{width:19px;height:19px}

  /* Buttons */
  .btn-row{display:flex;gap:8px}
  .btn{flex:1;padding:10px 8px;border-radius:6px;border:1px solid var(--border);background:transparent;color:var(--text-dim);font-family:var(--mono);font-size:10px;font-weight:500;letter-spacing:.1em;text-transform:uppercase;cursor:pointer;transition:all .15s}
  .btn:hover{background:var(--surface2);color:var(--text)}
  .btn.estop{color:var(--red);border-color:var(--red-dim);background:rgba(239,68,68,.05)}
  .btn.estop:hover{background:rgba(239,68,68,.14);border-color:var(--red)}
  .btn.disarm{color:var(--teal);border-color:var(--teal-dim)}
  .btn.disarm:hover{background:rgba(20,184,166,.08);border-color:var(--teal)}
  .btn.idle{color:#a78bfa;border-color:#3b2a7c}
  .btn.idle:hover{background:rgba(167,139,250,.08);border-color:#a78bfa}

  /* Warning banner */
  .warn-banner{width:100%;max-width:700px;font-size:11px;color:#fb923c;background:rgba(249,115,22,.07);border:1px solid rgba(249,115,22,.2);border-radius:8px;padding:10px 14px;margin-bottom:14px;line-height:1.6;letter-spacing:.02em}
  .warn-banner strong{color:var(--amber)}

  /* Drone viz */
  .viz-wrap{display:flex;justify-content:center;margin-bottom:16px}

  /* Footer */
  .footer{font-size:9px;color:var(--text-dim);text-align:center;letter-spacing:.1em;margin-top:18px;line-height:1.8}
  .footer span{color:var(--text-dim);opacity:.6}
</style>
</head>
<body>

<header>
  <div>
    <div class="title"><span>/</span>msp_motor_ctrl<sub>MSP_SET_MOTOR · 214</sub></div>
  </div>
  <div class="status-row">
    <div class="dot" id="dot"></div>
    <div class="arm-badge" id="arm-badge">unknown</div>
  </div>
</header>

<div class="warn-banner">
  <strong>FC must be DISARMED</strong> for MSP_SET_MOTOR to override the mixer.
  Use the <strong>DISARM</strong> button below or set your arm switch low before moving sliders.
</div>

<!-- Drone viz -->
<div style="width:100%;max-width:700px">
  <div class="viz-wrap">
    <svg width="150" height="150" viewBox="0 0 160 160">
      <line x1="80" y1="80" x2="28"  y2="28"  stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="132" y2="28"  stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="28"  y2="132" stroke="#1e2d3d" stroke-width="3"/>
      <line x1="80" y1="80" x2="132" y2="132" stroke="#1e2d3d" stroke-width="3"/>
      <rect x="60" y="60" width="40" height="40" rx="6" fill="#141b24" stroke="#1e2d3d" stroke-width="1"/>
      <circle cx="80" cy="65" r="3" fill="#f97316" opacity=".8"/>
      <circle id="vm0" cx="28"  cy="28"  r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="vm1" cx="132" cy="28"  r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="vm2" cx="132" cy="132" r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <circle id="vm3" cx="28"  cy="132" r="14" fill="#141b24" stroke="#1e2d3d" stroke-width="1.5"/>
      <text x="28"  y="32"  text-anchor="middle" font-size="9" fill="#4a5568" font-family="monospace">M1</text>
      <text x="132" y="32"  text-anchor="middle" font-size="9" fill="#4a5568" font-family="monospace">M2</text>
      <text x="132" y="136" text-anchor="middle" font-size="9" fill="#4a5568" font-family="monospace">M3</text>
      <text x="28"  y="136" text-anchor="middle" font-size="9" fill="#4a5568" font-family="monospace">M4</text>
    </svg>
  </div>
</div>

<!-- Master -->
<div class="panel">
  <div class="plabel">Master throttle</div>
  <div class="master-wrap">
    <span class="master-label">ALL MOTORS</span>
    <input type="range" class="master-slider" id="master" min="1000" max="2000" step="1" value="1000">
    <div>
      <div class="master-readout" id="mval">1000</div>
      <div class="master-sub">µs PWM</div>
    </div>
  </div>
</div>

<!-- Individual motors -->
<div class="panel">
  <div class="plabel">Individual motors — MSP_SET_MOTOR ch 0–3</div>
  <div class="motors-grid">

    <div class="mcard" id="c0">
      <div class="mpos-tag">FRONT-LEFT</div>
      <div class="mhead"><span class="mid-label">M1</span><span class="mdir">CCW</span></div>
      <div class="mreadout" id="v0">1000<span class="munit">µs</span></div>
      <div class="mpct" id="p0">0%</div>
      <div class="bar-bg"><div class="bar-fill" id="b0" style="width:0%"></div></div>
      <input type="range" id="s0" min="1000" max="2000" step="1" value="1000">
    </div>

    <div class="mcard" id="c1">
      <div class="mpos-tag">FRONT-RIGHT</div>
      <div class="mhead"><span class="mid-label">M2</span><span class="mdir">CW</span></div>
      <div class="mreadout" id="v1">1000<span class="munit">µs</span></div>
      <div class="mpct" id="p1">0%</div>
      <div class="bar-bg"><div class="bar-fill" id="b1" style="width:0%"></div></div>
      <input type="range" id="s1" min="1000" max="2000" step="1" value="1000">
    </div>

    <div class="mcard" id="c2">
      <div class="mpos-tag">REAR-RIGHT</div>
      <div class="mhead"><span class="mid-label">M3</span><span class="mdir">CCW</span></div>
      <div class="mreadout" id="v2">1000<span class="munit">µs</span></div>
      <div class="mpct" id="p2">0%</div>
      <div class="bar-bg"><div class="bar-fill" id="b2" style="width:0%"></div></div>
      <input type="range" id="s2" min="1000" max="2000" step="1" value="1000">
    </div>

    <div class="mcard" id="c3">
      <div class="mpos-tag">REAR-LEFT</div>
      <div class="mhead"><span class="mid-label">M4</span><span class="mdir">CW</span></div>
      <div class="mreadout" id="v3">1000<span class="munit">µs</span></div>
      <div class="mpct" id="p3">0%</div>
      <div class="bar-bg"><div class="bar-fill" id="b3" style="width:0%"></div></div>
      <input type="range" id="s3" min="1000" max="2000" step="1" value="1000">
    </div>

  </div>
</div>

<!-- Actions -->
<div class="panel">
  <div class="plabel">Actions</div>
  <div class="btn-row">
    <button class="btn estop"  onclick="eStop()">E-STOP</button>
    <button class="btn disarm" onclick="sendDisarm()">DISARM FC</button>
    <button class="btn idle"   onclick="setAll(1100)">MIN SPIN · 1100</button>
    <button class="btn"        onclick="setAll(1500)">MID · 1500</button>
  </div>
</div>

<div class="footer">
  MSP_SET_MOTOR (214) · UDP <span id="target-addr">127.0.0.1:14560</span> · 50 Hz<br>
  <span>PWM range 1000 µs (off) → 2000 µs (full) · FC must be disarmed</span>
</div>

<script>
  const pwm = [1000,1000,1000,1000];
  const MAX=2000, MIN=1000, RANGE=MAX-MIN;
  let masterLock=false;

  function lerp(a,b,t){return a+(b-a)*t}
  function speedColor(v){
    const t=(v-MIN)/RANGE;
    if(t<0.001) return '#1e2d3d';
    if(t<0.5){const u=t*2;return`rgb(${Math.round(lerp(30,249,u))},${Math.round(lerp(45,115,u))},${Math.round(lerp(61,22,u))})`}
    const u=(t-.5)*2;
    return`rgb(${Math.round(lerp(249,255,u))},${Math.round(lerp(115,200,u))},${Math.round(lerp(22,100,u))})`;
  }

  function updateCard(i, v){
    v=Math.round(v);
    const pct=((v-MIN)/RANGE*100).toFixed(1);
    const col=speedColor(v);
    document.getElementById(`v${i}`).innerHTML=`${v}<span class="munit">µs</span>`;
    document.getElementById(`p${i}`).textContent=pct+'%';
    document.getElementById(`b${i}`).style.width=pct+'%';
    document.getElementById(`b${i}`).style.background=col;
    document.getElementById(`s${i}`).value=v;
    document.getElementById(`c${i}`).classList.toggle('active',  v>MIN);
    document.getElementById(`c${i}`).classList.toggle('spinning',v>1100);
    const circ=document.getElementById(`vm${i}`);
    circ.style.stroke=v>MIN?col:'#1e2d3d';
    circ.style.strokeWidth=v>1100?'2.5':'1.5';
    // update master (avg)
    if(!masterLock){
      const avg=pwm.reduce((a,b)=>a+b,0)/4;
      document.getElementById('master').value=Math.round(avg);
      document.getElementById('mval').textContent=Math.round(avg);
    }
  }

  // Master
  document.getElementById('master').addEventListener('input',function(){
    masterLock=true;
    const v=parseInt(this.value);
    document.getElementById('mval').textContent=v;
    for(let i=0;i<4;i++){pwm[i]=v;updateCard(i,v);}
    masterLock=false;
  });

  // Individual
  for(let i=0;i<4;i++){
    document.getElementById(`s${i}`).addEventListener('input',function(){
      pwm[i]=parseInt(this.value);
      updateCard(i,pwm[i]);
    });
  }

  // Quick actions
  function eStop(){setAll(MIN);}
  function setAll(v){
    for(let i=0;i<4;i++){pwm[i]=v;updateCard(i,v);}
    document.getElementById('master').value=v;
    document.getElementById('mval').textContent=v;
  }
  async function sendDisarm(){
    await fetch('/disarm',{method:'POST'});
  }

  // ── Publish loop (20 Hz to server, server → 50 Hz to FC) ──
  const dot=document.getElementById('dot');
  const armBadge=document.getElementById('arm-badge');

  async function push(){
    try{
      await fetch('/pwm',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({pwm})});
      dot.className='dot live';
    }catch(e){dot.className='dot error';}
  }

  async function pollArm(){
    try{
      const r=await fetch('/pwm');
      const d=await r.json();
      armBadge.textContent=d.arm;
      armBadge.className='arm-badge '+d.arm;
    }catch{}
  }

  setInterval(push, 50);       // send slider values
  setInterval(pollArm, 400);   // update arm badge

  // Show configured target
  fetch('/pwm').then(r=>r.json()).then(()=>{}).catch(()=>{});
</script>
</body>
</html>"""


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    global _udp, _host, _port

    parser = argparse.ArgumentParser(
        description="MSP_SET_MOTOR UI for esp-fc SITL"
    )
    parser.add_argument("--host",   default="127.0.0.1", help="SITL UDP host (default 127.0.0.1)")
    parser.add_argument("--port",   type=int, default=14560, help="SITL UDP port (default 14560)")
    parser.add_argument("--ui-port",type=int, default=5001,  help="Web UI port (default 5001)")
    args = parser.parse_args()

    _host = args.host
    _port = args.port

    _udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    _udp.setblocking(False)

    print(f"\n  MSP target  →  udp://{_host}:{_port}")
    print(f"  Motor UI    →  http://localhost:{args.ui_port}\n")

    # Publish loop
    threading.Thread(target=_publish_loop, daemon=True).start()

    # Status poll (needs blocking socket — use a separate one)
    status_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    status_sock.settimeout(0.15)
    # Monkey-patch _udp for status poll to use its own socket
    import types
    orig_udp = _udp

    def _status_poll_inner():
        global _arm_state, _arm_flags
        while _running:
            try:
                status_sock.sendto(msp_status_req(), (_host, _port))
                data, _ = status_sock.recvfrom(256)
                idx = data.find(b"$M>")
                if idx >= 0:
                    pl = idx + 5
                    if len(data) >= pl + 10:
                        flags = struct.unpack_from("<I", data, pl + 6)[0]
                        _arm_flags = flags
                        _arm_state = "disarmed" if flags != 0 else "armed"
            except (OSError, struct.error):
                pass
            time.sleep(0.25)

    threading.Thread(target=_status_poll_inner, daemon=True).start()

    threading.Timer(1.2, lambda: webbrowser.open(f"http://localhost:{args.ui_port}")).start()
    app.run(host="0.0.0.0", port=args.ui_port, debug=False, use_reloader=False)


if __name__ == "__main__":
    main()

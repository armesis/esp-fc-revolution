#!/usr/bin/env python3
"""
esp-fc Configurator Dashboard — Betaflight Configurator style
Protocols:
  MAVLink v1 UDP  14550 <-> 14560 : HEARTBEAT, ATTITUDE, HIL_ACTUATOR_CONTROLS
  MSP v1 serial   /tmp/espfc_msp  : RC channels, raw IMU, motor µs, full PIDs
Tabs: Receiver | Motors | Sensors | Tuning | CLI
"""

import math
import queue
import socket
import struct
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import scrolledtext

try:
    import serial
    _SERIAL_OK = True
except ImportError:
    _SERIAL_OK = False

# ── Network / serial ──────────────────────────────────────────────────────────
SITL_HOST   = "127.0.0.1"
SITL_PORT   = 14560
LISTEN_PORT = 14550
MSP_PATH    = "/tmp/espfc_msp"
MSP_BAUD    = 115200

# ── MSP command IDs ───────────────────────────────────────────────────────────
MSP_IDENT        = 100
MSP_STATUS       = 101
MSP_RAW_IMU      = 102
MSP_MOTOR        = 104
MSP_RC           = 105
MSP_ATTITUDE     = 108
MSP_PID          = 112
MSP_SET_PID      = 202
MSP_SET_MOTOR    = 214
MSP_EEPROM_WRITE = 250

# ── QuadX mixer: output slots 0-3 → (roll, pitch, yaw) vectors ───────────────
QUADX_VECTORS = [(-1,+1,-1), (-1,-1,+1), (+1,+1,+1), (+1,-1,-1)]
MOTOR_LABELS  = ["RR", "FR", "RL", "FL"]

# ── Names ─────────────────────────────────────────────────────────────────────
PID_AXIS_NAMES = ["roll","pitch","yaw","alt","pos","posr","navr","level","mag","vel"]
RC_NAMES       = ["ROLL","PITCH","YAW","THR","AUX1","AUX2","AUX3","AUX4"]

# ── Graph ─────────────────────────────────────────────────────────────────────
GRAPH_W = 540
GRAPH_H = 120
GRAPH_N = 300   # ring-buffer depth

# ── Palette ───────────────────────────────────────────────────────────────────
BG       = "#16181d"
PANEL    = "#1e2028"
BORDER   = "#2a2d3a"
TACT     = "#2563eb"   # active tab
TIDL     = "#1e2028"   # idle tab
BAR_BG   = "#252833"
BAR_OK   = "#22c55e"
BAR_WARN = "#f59e0b"
BAR_ERR  = "#ef4444"
BAR_BLUE = "#3b82f6"
HI       = "#e2e8f0"
LO       = "#64748b"
DIM      = "#475569"
GRID     = "#252833"
GR       = "#ef4444"   # graph red
GG       = "#22c55e"   # graph green
GB       = "#3b82f6"   # graph blue
ARM_ON   = "#22c55e"
ARM_OFF  = "#ef4444"
HDR      = "#0f1117"

# ── MAVLink helpers ───────────────────────────────────────────────────────────
def _x25(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        t = b ^ (crc & 0xFF); t ^= (t << 4) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc

def _mav1(mid, payload, crc_extra, seq):
    hdr = bytes([len(payload), seq & 0xFF, 255, 190, mid])
    crc = _x25(hdr + payload + bytes([crc_extra]))
    return bytes([0xFE]) + hdr + payload + struct.pack('<H', crc)

def pkt_hb(seq):
    return _mav1(0, struct.pack('<IBBBBB', 0, 6, 8, 192, 4, 3), 50, seq)

def pkt_arm(arm: bool, seq):
    p = struct.pack('<7fHBBB', 1.0 if arm else 0.0, 0,0,0,0,0,0, 400, 1,1,0)
    return _mav1(76, p, 152, seq)

def pkt_manual(x, y, z, r, seq):
    return _mav1(69, struct.pack('<hhhhHB', x, y, z, r, 0, 0), 243, seq)

def pkt_param_set(name: str, value: float, seq: int) -> bytes:
    payload  = struct.pack('<fBB', value, 1, 1)
    name_b   = name.encode('ascii')[:16].ljust(16, b'\x00')
    payload += name_b + bytes([9])   # MAV_PARAM_TYPE_REAL32
    return _mav1(23, payload, 168, seq)

def parse_mav(buf: bytearray):
    out, i = [], 0
    while i < len(buf):
        if buf[i] == 0xFE and i + 6 <= len(buf):
            plen = buf[i+1]; total = 6 + plen + 2
            if i + total > len(buf): break
            out.append((buf[i+5], bytes(buf[i+6:i+6+plen]))); i += total
        elif buf[i] == 0xFD and i + 10 <= len(buf):
            plen = buf[i+1]; sig = 13 if buf[i+2] & 1 else 0; total = 10 + plen + 2 + sig
            if i + total > len(buf): break
            mid = buf[i+7] | (buf[i+8] << 8) | (buf[i+9] << 16)
            out.append((mid, bytes(buf[i+10:i+10+plen]))); i += total
        else:
            i += 1
    del buf[:i]; return out

def dec_hb(p):    return bool(p[7] & 0x80) if len(p) >= 9 else None
def dec_att(p):
    if len(p) < 28: return None
    _, r, p2, y, rr, pr, yr = struct.unpack_from('<Iffffff', p)
    return r, p2, y, rr, pr, yr
def dec_hil(p):
    if len(p) < 81: return None
    return list(struct.unpack_from('<16f', p, 16)[:4])

def dec_named_value_float(p):
    if len(p) < 14: return None
    value = struct.unpack_from('<f', p, 4)[0]
    name  = p[8:18].rstrip(b'\x00').decode('ascii', errors='replace')
    return name, value

# ── MSP v1 helpers ────────────────────────────────────────────────────────────
def msp_req(cmd: int, payload: bytes = b'') -> bytes:
    ln = len(payload); cs = ln ^ cmd
    for b in payload: cs ^= b
    return bytes([0x24, 0x4D, 0x3C, ln, cmd]) + payload + bytes([cs & 0xFF])

def parse_msp(buf: bytearray):
    out = []
    while len(buf) >= 6:
        if buf[0] == 0x24 and buf[1] == 0x4D and buf[2] in (0x3E, 0x21):
            plen = buf[3]
            if len(buf) < 6 + plen: break
            cmd = buf[4]; payload = bytes(buf[5:5+plen]); crc = buf[5+plen]
            chk = plen ^ cmd
            for b in payload: chk ^= b
            if (chk & 0xFF) == crc and buf[2] == 0x3E:
                out.append((cmd, payload))
            del buf[:6+plen]
        else:
            del buf[:1]
    return out

def dec_msp_rc(p):
    n = len(p) // 2
    return list(struct.unpack_from(f'<{n}H', p)) if n else []

def dec_msp_imu(p):
    if len(p) < 18: return None
    v = struct.unpack_from('<9h', p)
    ax, ay, az = v[0]/2048*9.80665, v[1]/2048*9.80665, v[2]/2048*9.80665
    return (ax, ay, az), (float(v[3]), float(v[4]), float(v[5]))

def dec_msp_motor(p):
    if len(p) < 16: return None
    return list(struct.unpack_from('<8H', p))

def dec_msp_pid(p):
    if len(p) < 30: return None
    return [(p[i*3], p[i*3+1], p[i*3+2]) for i in range(10)]

def enc_msp_set_pid(pids):
    d = bytearray(30)
    for i, (P, I, D) in enumerate(pids):
        d[i*3], d[i*3+1], d[i*3+2] = int(P)&0xFF, int(I)&0xFF, int(D)&0xFF
    return bytes(d)

def enc_msp_set_motor(us_list):
    """8 × uint16 little-endian; pads unused channels to 1000."""
    vals = (list(us_list) + [1000] * 8)[:8]
    return struct.pack('<8H', *vals)

# ── MAVLink thread ────────────────────────────────────────────────────────────
class MAVThread(threading.Thread):
    def __init__(self, cb):
        super().__init__(daemon=True)
        self._cb = cb; self._q = queue.Queue(); self._seq = 0
        self.rx_rate = 0.0; self._cnt = 0; self._ts = time.monotonic()

    def seq(self):
        v = self._seq; self._seq = (v+1) & 0xFF; return v

    def send(self, pkt): self._q.put(pkt)

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", LISTEN_PORT)); sock.setblocking(False)
        buf, t_hb = bytearray(), 0
        while True:
            now = time.monotonic()
            if now - t_hb >= 1.0:
                sock.sendto(pkt_hb(self.seq()), (SITL_HOST, SITL_PORT)); t_hb = now
                dt = now - self._ts
                if dt > 0: self.rx_rate = self._cnt / dt
                self._cnt = 0; self._ts = now
            while not self._q.empty():
                try: sock.sendto(self._q.get_nowait(), (SITL_HOST, SITL_PORT))
                except queue.Empty: break
            try:
                data, _ = sock.recvfrom(4096); buf.extend(data)
                for mid, pl in parse_mav(buf):
                    self._cnt += 1; self._cb(mid, pl)
            except (BlockingIOError, OSError): pass
            time.sleep(0.002)

# ── MSP thread ────────────────────────────────────────────────────────────────
class MSPThread(threading.Thread):
    def __init__(self, cb):
        super().__init__(daemon=True)
        self._cb = cb; self._cli_q = queue.Queue(); self.connected = False

    def request(self, cmd, payload=b'', cb=None):
        self._cli_q.put((cmd, payload, cb or (lambda c, p: None)))

    def run(self):
        if not _SERIAL_OK: return
        buf = bytearray(); poll = [MSP_RC, MSP_RAW_IMU, MSP_MOTOR]; idx = 0; port = None
        while True:
            if port is None:
                try:
                    port = serial.Serial(MSP_PATH, MSP_BAUD, timeout=0.05)
                    buf.clear(); self.connected = True
                except Exception:
                    self.connected = False; time.sleep(2.0); continue
            try:
                if not self._cli_q.empty():
                    cmd, payload, cb = self._cli_q.get_nowait()
                    port.write(msp_req(cmd, payload)); time.sleep(0.06)
                    raw = port.read(512)
                    if raw:
                        tmp = bytearray(raw)
                        frames = parse_msp(tmp)
                        if frames: cb(frames[0][0], frames[0][1])
                        else:      cb(cmd, b'')
                else:
                    port.write(msp_req(poll[idx % len(poll)])); idx += 1
                raw = port.read(256)
                if raw:
                    buf.extend(raw)
                    for c, p in parse_msp(buf): self._cb(c, p)
            except Exception:
                try: port.close()
                except Exception: pass
                port = None; self.connected = False; time.sleep(1.0)
            time.sleep(0.010)

# ── Rolling graph (canvas-based, no matplotlib) ───────────────────────────────
class RollingGraph:
    def __init__(self, canvas, W, H, colors, y_range):
        self.cv = canvas; self.W = W; self.H = H; self.y_range = y_range
        n = len(colors)
        self.data = [deque([0.0]*GRAPH_N, maxlen=GRAPH_N) for _ in range(n)]
        self.vals = [0.0]*n
        canvas.config(width=W, height=H, bg=PANEL, bd=0, highlightthickness=0)
        canvas.create_rectangle(0, 0, W, H, fill=PANEL, outline="")
        for i in range(1, 4):
            y = i * H // 4
            canvas.create_line(0, y, W, y, fill=GRID, dash=(2, 4))
        canvas.create_line(0, H//2, W, H//2, fill=BORDER)
        self._lines = [canvas.create_line(0, H//2, W, H//2, fill=c, width=1)
                       for c in colors]

    def push(self, *vals):
        for i, v in enumerate(vals):
            self.data[i].append(v); self.vals[i] = v

    def redraw(self):
        W, H, yr = self.W, self.H, self.y_range; half = H / 2
        for i, lid in enumerate(self._lines):
            pts = []
            for j, v in enumerate(self.data[i]):
                x = int(j * W / GRAPH_N)
                y = int(half - v * half / yr)
                pts += [x, max(1, min(H-1, y))]
            if len(pts) >= 4: self.cv.coords(lid, pts)

# ── Dashboard ─────────────────────────────────────────────────────────────────
class Dashboard(tk.Tk):
    def __init__(self):
        super().__init__()
        self.withdraw()  # hide while building to prevent progressive rendering
        self.title("esp-fc Configurator"); self.configure(bg=BG)
        self.geometry("1280x800"); self.minsize(960, 640)

        import tkinter.font as tkf
        self._f   = tkf.Font(family="Monospace", size=9)
        self._fb  = tkf.Font(family="Monospace", size=9,  weight="bold")
        self._fs  = tkf.Font(family="Monospace", size=8)
        self._fl  = tkf.Font(family="Monospace", size=11, weight="bold")

        # shared state
        self.armed      = False
        self.attitude   = (0.0,)*6
        self.mot_norm   = [-1.0]*4
        self.rc_us      = [1500]*8
        self.accel      = (0.0, 0.0, 9.81)
        self.gyro       = (0.0, 0.0, 0.0)
        self.motor_us   = [1000]*8
        self.pids       = [(0, 0, 0)]*10
        self.baro_raw    = 0.0
        self.baro_filt   = 0.0
        self.baro_target = 0.0
        # PID telemetry (from NAMED_VALUE_FLOAT at 50 Hz)
        self.rrate_sp = 0.0; self.prate_sp = 0.0; self.yrate_sp = 0.0
        self.roll_sp  = 0.0; self.pitch_sp = 0.0
        self.rpid_out = 0.0; self.ppid_out = 0.0; self.ypid_out = 0.0
        self._alt_hold   = False

        self._cli_hist  = []; self._cli_hidx = -1
        self._active    = "RECEIVER"

        self._mav = MAVThread(self._on_mav); self._mav.start()
        self._msp = MSPThread(self._on_msp); self._msp.start()

        self._motor_g = None   # set by _build_motors

        self._build_header()
        self._build_tabs()
        self._switch("RECEIVER")
        self.deiconify()  # show now that all widgets are built
        self.after(2500, lambda: self._msp.request(MSP_PID, cb=self._store_pids))
        self.after(33, self._refresh)

    # ── callbacks ─────────────────────────────────────────────────────────────
    def _on_mav(self, mid, pl):
        if mid == 0:
            r = dec_hb(pl)
            if r is not None: self.armed = r
        elif mid == 30:
            r = dec_att(pl)
            if r: self.attitude = r
        elif mid == 93:
            r = dec_hil(pl)
            if r: self.mot_norm = r
        elif mid == 251:
            r = dec_named_value_float(pl)
            if r:
                name, val = r
                if   name == 'BARO_RAW_M':  self.baro_raw    = val
                elif name == 'BARO_FILT':   self.baro_filt   = val
                elif name == 'ALT_TARGET':  self.baro_target = val
                elif name == 'RRATE_SP':    self.rrate_sp    = val
                elif name == 'PRATE_SP':    self.prate_sp    = val
                elif name == 'YRATE_SP':    self.yrate_sp    = val
                elif name == 'ROLL_SP':     self.roll_sp     = val
                elif name == 'PITCH_SP':    self.pitch_sp    = val
                elif name == 'RPID_OUT':    self.rpid_out    = val
                elif name == 'PPID_OUT':    self.ppid_out    = val
                elif name == 'YPID_OUT':    self.ypid_out    = val

    def _on_msp(self, cmd, pl):
        if cmd == MSP_RC:
            v = dec_msp_rc(pl)
            if v: self.rc_us = (v + [1500]*8)[:8]
        elif cmd == MSP_RAW_IMU:
            r = dec_msp_imu(pl)
            if r: self.accel, self.gyro = r
        elif cmd == MSP_MOTOR:
            r = dec_msp_motor(pl)
            if r: self.motor_us = r

    def _store_pids(self, cmd, pl):
        r = dec_msp_pid(pl)
        if r: self.pids = r

    def _seq(self): return self._mav.seq()

    # ── header ────────────────────────────────────────────────────────────────
    def _build_header(self):
        h = tk.Frame(self, bg=HDR, height=46); h.pack(fill="x"); h.pack_propagate(False)
        tk.Label(h, text="esp-fc Configurator", bg=HDR, fg=HI, font=self._fl,
                 padx=14).pack(side="left", pady=8)
        rhs = tk.Frame(h, bg=HDR); rhs.pack(side="right", padx=12)
        self._arm_lbl = tk.Label(rhs, text=" DISARMED ", bg=ARM_OFF, fg="white",
                                 font=self._fb, padx=6, pady=1)
        self._arm_lbl.pack(side="left", padx=6, pady=10)
        for txt, arm in [("  ARM  ", True), ("DISARM", False)]:
            col = ARM_ON if arm else ARM_OFF
            tk.Button(rhs, text=txt, bg=PANEL, fg=col, font=self._fs,
                      relief="flat", bd=0, padx=6, pady=2,
                      command=lambda a=arm: self._mav.send(pkt_arm(a, self._seq()))
                      ).pack(side="left", padx=2, pady=10)
        tk.Frame(rhs, bg=BORDER, width=1).pack(side="left", fill="y", padx=8, pady=6)
        self._mav_lbl = tk.Label(rhs, text="MAVLink ●", bg=HDR, fg=LO, font=self._fs)
        self._mav_lbl.pack(side="left", padx=4)
        self._msp_lbl = tk.Label(rhs, text="MSP ✘", bg=HDR, fg=LO, font=self._fs)
        self._msp_lbl.pack(side="left", padx=4)

    # ── tab framework ─────────────────────────────────────────────────────────
    def _build_tabs(self):
        bar = tk.Frame(self, bg=HDR, height=36); bar.pack(fill="x"); bar.pack_propagate(False)
        self._tab_btns = {}; self._tab_frames = {}
        for name in ["RECEIVER", "MOTORS", "SENSORS", "TUNING", "CLI"]:
            b = tk.Button(bar, text=name, bg=TIDL, fg=LO, font=self._fs,
                          relief="flat", bd=0, padx=18, pady=6, cursor="hand2",
                          command=lambda n=name: self._switch(n))
            b.pack(side="left"); self._tab_btns[name] = b
        tk.Frame(self, bg=BORDER, height=1).pack(fill="x")
        cnt = tk.Frame(self, bg=BG); cnt.pack(fill="both", expand=True)
        for name in ["RECEIVER", "MOTORS", "SENSORS", "TUNING", "CLI"]:
            f = tk.Frame(cnt, bg=BG)
            self._tab_frames[name] = f
            f.place(relx=0, rely=0, relwidth=1, relheight=1)
        self._build_receiver(self._tab_frames["RECEIVER"])
        self._build_motors(self._tab_frames["MOTORS"])
        self._build_sensors(self._tab_frames["SENSORS"])
        self._build_tuning(self._tab_frames["TUNING"])
        self._build_cli(self._tab_frames["CLI"])

    def _switch(self, name):
        for n, f in self._tab_frames.items():
            f.lift() if n == name else f.lower()
        for n, b in self._tab_btns.items():
            b.config(bg=TACT, fg="white") if n == name else b.config(bg=TIDL, fg=LO)
        self._active = name

    # ─────────────────────────────────────────────────────────────────────────
    # RECEIVER TAB
    # ─────────────────────────────────────────────────────────────────────────
    def _build_receiver(self, p):
        outer = tk.Frame(p, bg=BG); outer.pack(fill="both", expand=True, padx=18, pady=14)

        # Channel bars
        left = tk.LabelFrame(outer, text="  RC Channels  ", bg=PANEL, fg=LO,
                              font=self._fs, bd=0, highlightthickness=1,
                              highlightbackground=BORDER)
        left.pack(side="left", fill="y", padx=(0, 14))
        BW, BH = 260, 14
        self._rc_bars = []; self._rc_vals = []
        for i, name in enumerate(RC_NAMES):
            row = tk.Frame(left, bg=PANEL); row.pack(fill="x", padx=12, pady=4)
            tk.Label(row, text=f"{name:>7}", bg=PANEL, fg=LO, font=self._fs,
                     width=7, anchor="e").pack(side="left")
            cv = tk.Canvas(row, width=BW, height=BH+4, bg=BAR_BG, bd=0, highlightthickness=0)
            cv.pack(side="left", padx=6)
            cx = int((1500-900)/(2100-900)*BW)
            cv.create_line(cx, 0, cx, BH+4, fill=BORDER)
            fill = BAR_OK if i == 3 else BAR_BLUE
            cv.create_rectangle(0 if i==3 else cx, 2, 0 if i==3 else cx, BH+2,
                                 fill=fill, outline="", tags="bar")
            lbl = tk.Label(row, text="1500", bg=PANEL, fg=HI, font=self._fs, width=5)
            lbl.pack(side="left")
            self._rc_bars.append((cv, cx, BW, BH, i == 3))
            self._rc_vals.append(lbl)

        # Stick visualisers
        right = tk.Frame(outer, bg=BG); right.pack(side="left", fill="both", expand=True)
        tk.Label(right, text="Stick Positions", bg=BG, fg=LO,
                 font=self._fs).pack(pady=(0, 8))
        srow = tk.Frame(right, bg=BG); srow.pack()
        self._stick_cvs = []
        SZ = 140
        # (label, h_ch_idx, v_ch_idx, v_is_throttle)
        sticks = [("Left\nYAW / THR",   2, 3, True),
                  ("Right\nPITCH / ROLL", 1, 0, False)]
        for label, hi, vi, is_thr in sticks:
            col = tk.Frame(srow, bg=BG); col.pack(side="left", padx=18)
            tk.Label(col, text=label, bg=BG, fg=LO, font=self._fs,
                     justify="center").pack()
            cv = tk.Canvas(col, width=SZ, height=SZ, bg=BAR_BG,
                           bd=0, highlightthickness=1, highlightbackground=BORDER)
            cv.pack(pady=4)
            cv.create_line(SZ//2, 0, SZ//2, SZ, fill=BORDER)
            cv.create_line(0, SZ//2, SZ, SZ//2, fill=BORDER)
            dot = cv.create_oval(SZ//2-5, SZ//2-5, SZ//2+5, SZ//2+5,
                                 fill=BAR_BLUE, outline="")
            self._stick_cvs.append((cv, SZ, dot, hi, vi, is_thr))

    def _upd_receiver(self):
        us = self.rc_us
        for i, (cv, cx, BW, BH, is_thr) in enumerate(self._rc_bars):
            v = max(900, min(2100, us[i] if i < len(us) else 1500))
            norm = (v - 900) / 1200
            x2 = int(norm * BW)
            if is_thr:
                cv.coords("bar", 0, 2, x2, BH+2)
                cv.itemconfig("bar", fill=BAR_OK if v > 1100 else BAR_BG)
            else:
                x1, x2b = (cx, x2) if x2 >= cx else (x2, cx)
                cv.coords("bar", x1, 2, x2b, BH+2)
                cv.itemconfig("bar", fill=BAR_BLUE)
            self._rc_vals[i].config(text=str(v))

        for cv, SZ, dot, hi, vi, is_thr in self._stick_cvs:
            vh = us[hi] if hi < len(us) else 1500
            vv = us[vi] if vi < len(us) else 1500
            x = int((vh - 900) / 1200 * SZ)
            if is_thr:
                y = SZ - int((vv - 900) / 1200 * SZ)
            else:
                y = SZ//2 - int((vv - 1500) / 600 * (SZ//2))
            cv.coords(dot, max(5,min(SZ-5,x))-5, max(5,min(SZ-5,y))-5,
                           max(5,min(SZ-5,x))+5, max(5,min(SZ-5,y))+5)

    # ─────────────────────────────────────────────────────────────────────────
    # MOTORS TAB
    # ─────────────────────────────────────────────────────────────────────────
    def _build_motors(self, p):
        outer = tk.Frame(p, bg=BG); outer.pack(fill="both", expand=True, padx=18, pady=14)

        # ── Motor output history graph ────────────────────────────────────────
        mg_f = tk.LabelFrame(outer, text="  Motor Output History  ", bg=PANEL, fg=LO,
                             font=self._fs, bd=0, highlightthickness=1,
                             highlightbackground=BORDER)
        mg_f.pack(fill="x", pady=(0, 10))
        mg_row = tk.Frame(mg_f, bg=PANEL); mg_row.pack(fill="x", padx=10, pady=6)
        mg_cv = tk.Canvas(mg_row, bg=PANEL, bd=0, highlightthickness=0)
        mg_cv.pack(side="left")
        self._motor_g = RollingGraph(mg_cv, GRAPH_W, GRAPH_H,
                                     [GR, GG, GB, '#f59e0b'], 1.0)
        mg_leg = tk.Frame(mg_f, bg=PANEL); mg_leg.pack(anchor="w", padx=10, pady=(0, 4))
        for c, n in [(GR, "M0 RR"), (GG, "M1 FR"), (GB, "M2 RL"), ('#f59e0b', "M3 FL")]:
            tk.Label(mg_leg, text="━", bg=PANEL, fg=c, font=self._fb).pack(side="left", padx=2)
            tk.Label(mg_leg, text=n, bg=PANEL, fg=LO, font=self._fs).pack(side="left", padx=(0, 10))

        # Left column: diagram + bars
        left = tk.Frame(outer, bg=BG); left.pack(side="left", fill="y", padx=(0,16))

        diag_f = tk.LabelFrame(left, text="  Motor Layout (QuadX)  ", bg=PANEL, fg=LO,
                                font=self._fs, bd=0, highlightthickness=1,
                                highlightbackground=BORDER)
        diag_f.pack(fill="x", pady=(0,10))
        DW, DH = 280, 180
        self._diag = tk.Canvas(diag_f, width=DW, height=DH, bg=PANEL,
                               bd=0, highlightthickness=0)
        self._diag.pack(padx=12, pady=8)
        self._draw_diagram(DW, DH)

        bars_f = tk.LabelFrame(left, text="  Motor Outputs  ", bg=PANEL, fg=LO,
                                font=self._fs, bd=0, highlightthickness=1,
                                highlightbackground=BORDER)
        bars_f.pack(fill="x")
        brow = tk.Frame(bars_f, bg=PANEL); brow.pack(padx=12, pady=8)
        self._mbars = []
        for i in range(4):
            col = tk.Frame(brow, bg=PANEL); col.pack(side="left", padx=8)
            tk.Label(col, text=MOTOR_LABELS[i], bg=PANEL, fg=HI, font=self._fb).pack()
            tk.Label(col, text=f"M{i}", bg=PANEL, fg=DIM, font=self._fs).pack()
            cv = tk.Canvas(col, width=52, height=130, bg=BAR_BG, bd=0, highlightthickness=0)
            cv.pack(pady=2)
            cv.create_rectangle(0, 130, 52, 130, fill=BAR_BLUE, outline="", tags="bar")
            rl = tk.Label(col, text=" 0.00", bg=PANEL, fg=LO, font=self._fs); rl.pack()
            ul = tk.Label(col, text="1000µs", bg=PANEL, fg=LO, font=self._fs); ul.pack()
            self._mbars.append((cv, rl, ul))

        # ── Right column: per-motor test ──────────────────────────────────────
        right = tk.LabelFrame(outer, text="  Motor Test  ", bg=PANEL, fg=LO,
                               font=self._fs, bd=0, highlightthickness=1,
                               highlightbackground=BORDER)
        right.pack(side="left", fill="y", expand=True)

        self._safe_var = tk.BooleanVar(value=False)
        tk.Checkbutton(right, text="I confirm propellers are removed",
                       variable=self._safe_var, command=self._on_safety,
                       bg=PANEL, fg=HI, selectcolor=TACT, font=self._fs,
                       activebackground=PANEL, bd=0, highlightthickness=0
                       ).pack(anchor="w", padx=14, pady=(14, 4))

        self._test_var = tk.BooleanVar(value=False)
        self._test_chk = tk.Checkbutton(right,
                       text="Enable motor test (FC must be DISARMED)",
                       variable=self._test_var, command=self._on_test_toggle,
                       bg=PANEL, fg=HI, selectcolor=TACT, font=self._fs,
                       activebackground=PANEL, bd=0, highlightthickness=0, state="disabled")
        self._test_chk.pack(anchor="w", padx=14, pady=(0, 8))

        tk.Frame(right, bg=BORDER, height=1).pack(fill="x", padx=14, pady=4)

        # All-motors master
        mrow = tk.Frame(right, bg=PANEL); mrow.pack(fill="x", padx=14, pady=4)
        tk.Label(mrow, text="All motors", bg=PANEL, fg=LO, font=self._fs,
                 width=12, anchor="e").pack(side="left")
        self._master_us = tk.IntVar(value=1000)
        self._master_sl = tk.Scale(mrow, variable=self._master_us,
                                   from_=1000, to=2000, resolution=10,
                                   orient="horizontal", length=200, state="disabled",
                                   bg=PANEL, fg=HI, troughcolor=BAR_BG,
                                   highlightthickness=0, font=self._fs, showvalue=True)
        self._master_sl.pack(side="left", padx=6)
        self._master_us.trace_add("write", lambda *_: self._on_all_motors())

        # Per-motor sliders
        self._motor_vars = []
        self._motor_sls  = []
        for i in range(4):
            row = tk.Frame(right, bg=PANEL); row.pack(fill="x", padx=14, pady=2)
            tk.Label(row, text=f"M{i} {MOTOR_LABELS[i]}", bg=PANEL, fg=LO, font=self._fs,
                     width=12, anchor="e").pack(side="left")
            v = tk.IntVar(value=1000)
            sl = tk.Scale(row, variable=v, from_=1000, to=2000, resolution=10,
                          orient="horizontal", length=200, state="disabled",
                          bg=PANEL, fg=HI, troughcolor=BAR_BG,
                          highlightthickness=0, font=self._fs, showvalue=True)
            sl.pack(side="left", padx=6)
            v.trace_add("write", lambda *_, idx=i: self._send_motor_test())
            self._motor_vars.append(v)
            self._motor_sls.append(sl)

        tk.Button(right, text="Reset all to 1000", bg=BORDER, fg=HI, font=self._fs,
                  relief="flat", bd=0, padx=8, pady=2,
                  command=self._reset_motor_test
                  ).pack(anchor="e", padx=14, pady=10)

    def _draw_diagram(self, W, H):
        cv = self._diag; cx, cy = W//2, H//2
        bw, bh = 56, 56
        cv.create_rectangle(cx-bw//2, cy-bh//2, cx+bw//2, cy+bh//2,
                             fill="#252833", outline=BORDER)
        cv.create_line(cx-bw//2, cy-bh//2, cx+bw//2, cy+bh//2, fill=BORDER)
        cv.create_line(cx+bw//2, cy-bh//2, cx-bw//2, cy+bh//2, fill=BORDER)
        # 0=RR(BR) 1=FR(TR) 2=RL(BL) 3=FL(TL)
        pos = [(cx+72, cy+58), (cx+72, cy-58), (cx-72, cy+58), (cx-72, cy-58)]
        dirs = ["CW", "CCW", "CCW", "CW"]
        self._diag_ovals = []
        for i, (mx, my) in enumerate(pos):
            cv.create_line(cx, cy, mx, my, fill=BORDER, width=3)
            ov = cv.create_oval(mx-20, my-20, mx+20, my+20,
                                fill="#2a2d3a", outline=LO, width=1)
            self._diag_ovals.append(ov)
            cv.create_text(mx, my-2, text=f"M{i}", fill=HI,
                           font=("Monospace", 8, "bold"))
            cv.create_text(mx, my+10, text=MOTOR_LABELS[i], fill=LO,
                           font=("Monospace", 7))
            cv.create_text(mx, my-30, text=dirs[i], fill=DIM,
                           font=("Monospace", 7))

    def _upd_diagram(self):
        for i, ov in enumerate(self._diag_ovals):
            vn = (self.mot_norm[i] + 1.0) / 2.0
            r = int(0x3b * vn); g = int(0x82 * vn); b = int(0x2a + 0xcc * vn)
            self._diag.itemconfig(ov, fill=f"#{r:02x}{g:02x}{b:02x}")

    # ─────────────────────────────────────────────────────────────────────────
    # MOTOR TEST
    # ─────────────────────────────────────────────────────────────────────────
    def _on_safety(self):
        if self._safe_var.get():
            self._test_chk.config(state="normal")
        else:
            self._test_var.set(False)
            self._test_chk.config(state="disabled")
            self._disable_motor_test()

    def _on_test_toggle(self):
        if self._test_var.get():
            if self.armed:
                import sys; print("Motor test blocked: FC is ARMED. Disarm first.", file=sys.stderr)
                self._test_var.set(False)
                return
            self._set_motor_sliders("normal")
        else:
            self._disable_motor_test()

    def _set_motor_sliders(self, state):
        self._master_sl.config(state=state)
        for sl in self._motor_sls:
            sl.config(state=state)

    def _disable_motor_test(self):
        self._test_var.set(False)
        self._master_us.set(1000)
        for v in self._motor_vars:
            v.set(1000)
        self._set_motor_sliders("disabled")
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor([1000] * 4))

    def _on_all_motors(self):
        if not self._test_var.get():
            return
        self._bulk_update = True
        v = self._master_us.get()
        for mv in self._motor_vars:
            mv.set(v)
        self._bulk_update = False
        self._send_motor_test()

    def _send_motor_test(self):
        if not self._test_var.get() or getattr(self, '_bulk_update', False):
            return
        us = [v.get() for v in self._motor_vars]
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor(us))

    def _reset_motor_test(self):
        self._bulk_update = True
        self._master_us.set(1000)
        for v in self._motor_vars:
            v.set(1000)
        self._bulk_update = False
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor([1000] * 4))

    def _upd_motors(self):
        if self._motor_g is not None:
            self._motor_g.push(*[(v + 1.0) / 2.0 for v in self.mot_norm])
            self._motor_g.redraw()
        # Auto-disable motor test if FC arms while test is active
        if self._test_var.get() and self.armed:
            self._disable_motor_test()
        for i, (cv, rl, ul) in enumerate(self._mbars):
            v = self.mot_norm[i]; vn = (v+1.0)/2.0; vu = 1000+vn*1000
            h = int(vn*130)
            cv.coords("bar", 0, 130-h, 52, 130)
            rl.config(text=f"{v:+.2f}", fg=HI); ul.config(text=f"{vu:.0f}µs", fg=HI)
        self._upd_diagram()

    # ─────────────────────────────────────────────────────────────────────────
    # SENSORS TAB
    # ─────────────────────────────────────────────────────────────────────────
    def _build_sensors(self, p):
        outer = tk.Frame(p, bg=BG); outer.pack(fill="both", expand=True, padx=18, pady=14)
        self._gyro_g = self._make_graph_row(outer, "Gyroscope (dps)", 500)
        self._accel_g = self._make_graph_row(outer, "Accelerometer (m/s²)", 20)

        # Legend
        leg = tk.Frame(outer, bg=BG); leg.pack(anchor="w", pady=6)
        for c, n in [(GR,"X axis"), (GG,"Y axis"), (GB,"Z axis")]:
            tk.Label(leg, text="━", bg=BG, fg=c, font=self._fb).pack(side="left", padx=2)
            tk.Label(leg, text=n, bg=BG, fg=LO, font=self._fs).pack(side="left", padx=(0,10))

        self._gyro_lbls = []; self._accel_lbls = []
        # Numeric readouts are created inside _make_graph_row, stored in _g_lbls
        self._gyro_lbls  = self._sensor_lbls[0]
        self._accel_lbls = self._sensor_lbls[1]

        # ── Barometer panel ───────────────────────────────────────────────────
        baro_f = tk.LabelFrame(outer, text="  Barometer (m, relative)  ", bg=PANEL, fg=LO,
                               font=self._fs, bd=0, highlightthickness=1,
                               highlightbackground=BORDER)
        baro_f.pack(fill="x", pady=(0, 6))
        brow = tk.Frame(baro_f, bg=PANEL); brow.pack(fill="x", padx=10, pady=6)

        bcv = tk.Canvas(brow, bg=PANEL, bd=0, highlightthickness=0)
        bcv.pack(side="left")
        self._baro_g = RollingGraph(bcv, GRAPH_W, GRAPH_H, [BAR_WARN, GB, GG], 5)

        rout = tk.Frame(brow, bg=PANEL); rout.pack(side="left", padx=10, fill="y")
        tk.Label(rout, text="Raw (m)",      bg=PANEL, fg=BAR_WARN, font=self._fs).pack(anchor="w")
        self._baro_raw_lbl = tk.Label(rout, text="  0.000", bg=PANEL, fg=HI, font=self._fb)
        self._baro_raw_lbl.pack(anchor="w", pady=2)
        tk.Label(rout, text="Filtered (m)", bg=PANEL, fg=GB,       font=self._fs).pack(anchor="w")
        self._baro_filt_lbl = tk.Label(rout, text="  0.000", bg=PANEL, fg=HI, font=self._fb)
        self._baro_filt_lbl.pack(anchor="w", pady=2)
        tk.Label(rout, text="Target (m)",   bg=PANEL, fg=GG,       font=self._fs).pack(anchor="w")
        self._baro_target_lbl = tk.Label(rout, text="  0.000", bg=PANEL, fg=HI, font=self._fb)
        self._baro_target_lbl.pack(anchor="w", pady=2)
        tk.Label(rout, text="Δ (m)",        bg=PANEL, fg=LO,       font=self._fs).pack(anchor="w")
        self._baro_delta_lbl = tk.Label(rout, text="  0.000", bg=PANEL, fg=HI, font=self._fb)
        self._baro_delta_lbl.pack(anchor="w", pady=2)

        # ALT HOLD toggle button
        self._alt_hold_btn = tk.Button(
            rout, text="ALT HOLD OFF", bg=ARM_OFF, fg="white",
            font=self._fs, relief="flat", bd=0, padx=8, pady=4,
            command=self._toggle_alt_hold)
        self._alt_hold_btn.pack(anchor="w", pady=(8, 2))

        bleg = tk.Frame(outer, bg=BG); bleg.pack(anchor="w", pady=(0, 4))
        for color, name in [(BAR_WARN, "Raw alt"), (GB, "2 Hz IIR filtered"), (GG, "Alt target")]:
            tk.Label(bleg, text="━", bg=BG, fg=color, font=self._fb).pack(side="left", padx=2)
            tk.Label(bleg, text=name, bg=BG, fg=LO,
                     font=self._fs).pack(side="left", padx=(0, 12))

    def _make_graph_row(self, parent, title, y_range):
        self._sensor_lbls = getattr(self, '_sensor_lbls', [])
        f = tk.LabelFrame(parent, text=f"  {title}  ", bg=PANEL, fg=LO, font=self._fs,
                          bd=0, highlightthickness=1, highlightbackground=BORDER)
        f.pack(fill="x", pady=(0,10))
        row = tk.Frame(f, bg=PANEL); row.pack(fill="x", padx=10, pady=6)
        cv = tk.Canvas(row, bg=PANEL, bd=0, highlightthickness=0)
        cv.pack(side="left")
        g = RollingGraph(cv, GRAPH_W, GRAPH_H, [GR, GG, GB], y_range)
        rout = tk.Frame(row, bg=PANEL); rout.pack(side="left", padx=10, fill="y")
        lbls = []
        for c, n in zip([GR,GG,GB], ["X","Y","Z"]):
            tk.Label(rout, text=f" {title[0]}{n}", bg=PANEL, fg=c,
                     font=self._fs).pack(anchor="w")
            lbl = tk.Label(rout, text="   0.000", bg=PANEL, fg=HI, font=self._fb)
            lbl.pack(anchor="w", pady=2)
            lbls.append(lbl)
        self._sensor_lbls.append(lbls)
        return g

    def _upd_sensors(self):
        gx, gy, gz = self.gyro; ax, ay, az = self.accel
        self._gyro_g.push(gx, gy, gz);   self._gyro_g.redraw()
        self._accel_g.push(ax, ay, az);  self._accel_g.redraw()
        for lbl, v in zip(self._gyro_lbls,  [gx, gy, gz]):
            lbl.config(text=f"{v:+8.1f}")
        for lbl, v in zip(self._accel_lbls, [ax, ay, az]):
            lbl.config(text=f"{v:+7.3f}")
        self._baro_g.push(self.baro_raw, self.baro_filt, self.baro_target)
        self._baro_g.redraw()
        self._baro_raw_lbl.config(text=f"{self.baro_raw:+7.3f}")
        self._baro_filt_lbl.config(text=f"{self.baro_filt:+7.3f}")
        self._baro_target_lbl.config(text=f"{self.baro_target:+7.3f}")
        self._baro_delta_lbl.config(text=f"{self.baro_raw - self.baro_filt:+7.3f}")
        ah_txt = "ALT HOLD ON " if self._alt_hold else "ALT HOLD OFF"
        ah_bg  = ARM_ON if self._alt_hold else ARM_OFF
        self._alt_hold_btn.config(text=ah_txt, bg=ah_bg)

    # ─────────────────────────────────────────────────────────────────────────
    # TUNING TAB
    # ─────────────────────────────────────────────────────────────────────────
    def _build_tuning(self, p):
        # Scrollable canvas so all 8 graphs fit regardless of window height
        container = tk.Frame(p, bg=BG); container.pack(fill="both", expand=True)
        vsb = tk.Scrollbar(container, orient="vertical"); vsb.pack(side="right", fill="y")
        cv  = tk.Canvas(container, bg=BG, bd=0, highlightthickness=0,
                        yscrollcommand=vsb.set)
        cv.pack(side="left", fill="both", expand=True)
        vsb.config(command=cv.yview)
        inner = tk.Frame(cv, bg=BG)
        inner.bind("<Configure>",
                   lambda e: cv.configure(scrollregion=cv.bbox("all")))
        cv.create_window((0, 0), window=inner, anchor="nw")
        # Mousewheel scrolling (Linux: Button-4/5, Windows/Mac: MouseWheel)
        cv.bind_all("<MouseWheel>",
                    lambda e: cv.yview_scroll(-1 * (e.delta // 120), "units"))
        cv.bind_all("<Button-4>",
                    lambda e: cv.yview_scroll(-1, "units"))
        cv.bind_all("<Button-5>",
                    lambda e: cv.yview_scroll(1, "units"))

        outer = inner  # all graph widgets packed into scrollable inner frame

        GOR = '#f59e0b'   # orange for setpoints

        # ── Rate loop ─────────────────────────────────────────────────────────
        tk.Label(outer, text="Rate Loop — Setpoint vs Actual", bg=BG, fg=HI,
                 font=self._fb).pack(anchor="w", padx=18, pady=(12, 2))

        self._rrate_g, self._rrate_lbls = self._make_tuning_graph(
            outer, "Roll Rate (dps)", 500, [GOR, GR], ["setpoint", "actual"])
        self._prate_g, self._prate_lbls = self._make_tuning_graph(
            outer, "Pitch Rate (dps)", 500, [GOR, GG], ["setpoint", "actual"])
        self._yrate_g, self._yrate_lbls = self._make_tuning_graph(
            outer, "Yaw Rate (dps)", 500, [GOR, GB], ["setpoint", "actual"])

        tk.Frame(outer, bg=BORDER, height=1).pack(fill="x", padx=18, pady=8)

        # ── Angle loop ────────────────────────────────────────────────────────
        tk.Label(outer, text="Angle Loop — Setpoint vs Actual", bg=BG, fg=HI,
                 font=self._fb).pack(anchor="w", padx=18, pady=(0, 2))

        self._roll_g,  self._roll_lbls  = self._make_tuning_graph(
            outer, "Roll Angle (deg)", 90, [GOR, GR], ["setpoint", "actual"])
        self._pitch_g, self._pitch_lbls = self._make_tuning_graph(
            outer, "Pitch Angle (deg)", 90, [GOR, GG], ["setpoint", "actual"])

        tk.Frame(outer, bg=BORDER, height=1).pack(fill="x", padx=18, pady=8)

        # ── PID outputs ───────────────────────────────────────────────────────
        tk.Label(outer, text="PID Outputs (pre-mixer)", bg=BG, fg=HI,
                 font=self._fb).pack(anchor="w", padx=18, pady=(0, 2))

        self._rpidout_g, self._rpidout_lbls = self._make_tuning_graph(
            outer, "Roll PID Out", 1.0, [GR], ["output"])
        self._ppidout_g, self._ppidout_lbls = self._make_tuning_graph(
            outer, "Pitch PID Out", 1.0, [GG], ["output"])
        self._ypidout_g, self._ypidout_lbls = self._make_tuning_graph(
            outer, "Yaw PID Out", 1.0, [GB], ["output"])

    def _make_tuning_graph(self, parent, title, y_range, colors, line_labels):
        """Create a labelled rolling graph with numeric readouts. Returns (graph, label_list)."""
        f = tk.LabelFrame(parent, text=f"  {title}  ", bg=PANEL, fg=LO, font=self._fs,
                          bd=0, highlightthickness=1, highlightbackground=BORDER)
        f.pack(fill="x", padx=18, pady=(0, 8))
        row = tk.Frame(f, bg=PANEL); row.pack(fill="x", padx=10, pady=6)
        gcv = tk.Canvas(row, bg=PANEL, bd=0, highlightthickness=0); gcv.pack(side="left")
        g = RollingGraph(gcv, GRAPH_W, GRAPH_H, colors, y_range)
        rout = tk.Frame(row, bg=PANEL); rout.pack(side="left", padx=10, fill="y")
        lbls = []
        for c, name in zip(colors, line_labels):
            tk.Label(rout, text=name, bg=PANEL, fg=c, font=self._fs).pack(anchor="w")
            lbl = tk.Label(rout, text="   0.000", bg=PANEL, fg=HI, font=self._fb)
            lbl.pack(anchor="w", pady=2)
            lbls.append(lbl)
        return g, lbls

    def _upd_tuning(self):
        r, p, y, rr, pr, yr = self.attitude
        toDeg = 180.0 / math.pi

        # Rate loop
        rr_d = rr * toDeg; pr_d = pr * toDeg; yr_d = yr * toDeg
        self._rrate_g.push(self.rrate_sp, rr_d); self._rrate_g.redraw()
        self._prate_g.push(self.prate_sp, pr_d); self._prate_g.redraw()
        self._yrate_g.push(self.yrate_sp, yr_d); self._yrate_g.redraw()
        self._rrate_lbls[0].config(text=f"{self.rrate_sp:+8.1f}")
        self._rrate_lbls[1].config(text=f"{rr_d:+8.1f}")
        self._prate_lbls[0].config(text=f"{self.prate_sp:+8.1f}")
        self._prate_lbls[1].config(text=f"{pr_d:+8.1f}")
        self._yrate_lbls[0].config(text=f"{self.yrate_sp:+8.1f}")
        self._yrate_lbls[1].config(text=f"{yr_d:+8.1f}")

        # Angle loop
        r_d = r * toDeg; p_d = p * toDeg
        self._roll_g.push(self.roll_sp, r_d);   self._roll_g.redraw()
        self._pitch_g.push(self.pitch_sp, p_d); self._pitch_g.redraw()
        self._roll_lbls[0].config(text=f"{self.roll_sp:+8.2f}")
        self._roll_lbls[1].config(text=f"{r_d:+8.2f}")
        self._pitch_lbls[0].config(text=f"{self.pitch_sp:+8.2f}")
        self._pitch_lbls[1].config(text=f"{p_d:+8.2f}")

        # PID outputs
        self._rpidout_g.push(self.rpid_out); self._rpidout_g.redraw()
        self._ppidout_g.push(self.ppid_out); self._ppidout_g.redraw()
        self._ypidout_g.push(self.ypid_out); self._ypidout_g.redraw()
        self._rpidout_lbls[0].config(text=f"{self.rpid_out:+7.3f}")
        self._ppidout_lbls[0].config(text=f"{self.ppid_out:+7.3f}")
        self._ypidout_lbls[0].config(text=f"{self.ypid_out:+7.3f}")

    # ─────────────────────────────────────────────────────────────────────────
    # CLI TAB
    # ─────────────────────────────────────────────────────────────────────────
    def _build_cli(self, p):
        outer = tk.Frame(p, bg=BG); outer.pack(fill="both", expand=True, padx=18, pady=14)

        tf = tk.Frame(outer, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        tf.pack(fill="both", expand=True, pady=(0,8))
        self._term = scrolledtext.ScrolledText(
            tf, bg="#0d0f14", fg="#22c55e", font=("Monospace", 9),
            relief="flat", bd=0, insertbackground="#22c55e",
            state="disabled", wrap="word", height=22)
        self._term.pack(fill="both", expand=True, padx=1, pady=1)
        for tag, fg in [("err",BAR_ERR),("dim",LO),("cmd","#f59e0b"),
                        ("ok","#22c55e"),("val","#93c5fd")]:
            self._term.tag_config(tag, foreground=fg)

        inp = tk.Frame(outer, bg=BG); inp.pack(fill="x")
        tk.Label(inp, text="# ", bg=BG, fg="#22c55e", font=self._fb).pack(side="left")
        self._cli_var = tk.StringVar()
        self._cli_ent = tk.Entry(inp, textvariable=self._cli_var, bg="#0d0f14", fg="#22c55e",
                                 insertbackground="#22c55e", font=self._f,
                                 relief="flat", bd=2)
        self._cli_ent.pack(side="left", fill="x", expand=True, padx=4)
        self._cli_ent.bind("<Return>", self._cli_send)
        self._cli_ent.bind("<Up>",     self._cli_up)
        self._cli_ent.bind("<Down>",   self._cli_dn)
        self._cli_ent.bind("<Tab>",    self._cli_tab)
        tk.Button(inp, text="Send",  bg=TACT,   fg="white", font=self._fs,
                  relief="flat", bd=0, padx=10, pady=3,
                  command=self._cli_send).pack(side="left", padx=4)
        tk.Button(inp, text="Clear", bg=BORDER, fg=HI, font=self._fs,
                  relief="flat", bd=0, padx=10, pady=3,
                  command=self._cli_clear).pack(side="left")

        self._tprint("esp-fc CLI  —  type 'help' for commands\n\n", "ok")

    def _tprint(self, txt, tag="ok"):
        self._term.config(state="normal")
        self._term.insert("end", txt, tag)
        self._term.see("end"); self._term.config(state="disabled")

    def _cli_clear(self):
        self._term.config(state="normal"); self._term.delete("1.0","end")
        self._term.config(state="disabled")

    def _cli_send(self, _=None):
        cmd = self._cli_var.get().strip()
        if not cmd: return
        self._cli_var.set(""); self._cli_hist.append(cmd); self._cli_hidx = -1
        self._tprint(f"# {cmd}\n", "cmd"); self._dispatch(cmd)

    def _cli_up(self, _=None):
        if not self._cli_hist: return
        self._cli_hidx = min(self._cli_hidx+1, len(self._cli_hist)-1)
        self._cli_var.set(self._cli_hist[-(self._cli_hidx+1)])

    def _cli_dn(self, _=None):
        if self._cli_hidx <= 0: self._cli_var.set(""); self._cli_hidx=-1; return
        self._cli_hidx -= 1; self._cli_var.set(self._cli_hist[-(self._cli_hidx+1)])

    _CLI_CMDS = ["help","version","status","get","set","dump","save","arm","disarm","althold"]

    def _cli_tab(self, _=None):
        cur = self._cli_var.get().split()
        prefix = cur[0] if cur else ""
        hits = [c for c in self._CLI_CMDS if c.startswith(prefix)]
        if len(hits) == 1: self._cli_var.set(hits[0]+" ")
        elif hits:         self._tprint("  "+" ".join(hits)+"\n","dim")
        return "break"

    _CLI_HELP = """\
  status              FC status (cycle time, arm state, connections)
  get                 list all PID values (roll/pitch/yaw)
  get <name>          get one value  e.g. get roll_p
  set <name>=<val>    set one value  e.g. set roll_p=50
  dump                dump all 10 PID axes
  save                write config to FC flash
  arm / disarm        arm or disarm via MAVLink
  althold on|off      enable / disable altitude hold
  version             firmware info
  help                this message

  PID names:  roll_p  roll_i  roll_d
              pitch_p pitch_i pitch_d
              yaw_p   yaw_i   yaw_d

  Suggested: roll_p=50 roll_i=50 roll_d=20
             pitch_p=50 pitch_i=50 pitch_d=20
             yaw_p=70 yaw_i=50 yaw_d=0\n\n"""

    def _dispatch(self, raw):
        parts = raw.strip().split(); cmd = parts[0].lower()
        if   cmd == "help":    self._tprint(self._CLI_HELP, "dim")
        elif cmd == "version": self._tprint("  esp-fc SITL — MAVLink+MSP dashboard\n","val")
        elif cmd == "status":  self._cli_status()
        elif cmd == "get":     self._cli_get(parts[1] if len(parts)>1 else None)
        elif cmd == "dump":    self._cli_dump()
        elif cmd == "set":
            if len(parts)<2 or "=" not in parts[1]:
                self._tprint("  Usage: set <name>=<value>\n","err")
            else:
                n, v = parts[1].split("=",1); self._cli_set(n.strip(), v.strip())
        elif cmd == "save":    self._cli_save()
        elif cmd == "arm":
            self._mav.send(pkt_arm(True, self._seq()))
            self._tprint("  ARM sent.\n","ok")
        elif cmd == "disarm":
            self._mav.send(pkt_arm(False, self._seq()))
            self._tprint("  DISARM sent.\n","ok")
        elif cmd == "althold":
            sub = parts[1].lower() if len(parts) > 1 else ""
            if sub == "on":
                self._alt_hold = True
            elif sub == "off":
                self._alt_hold = False
            else:
                self._tprint("  Usage: althold on|off\n","err"); return
            val = 1.0 if self._alt_hold else 0.0
            self._mav.send(pkt_param_set("FC_ALT_EN", val, self._seq()))
            self._tprint(f"  Alt hold {'ON' if self._alt_hold else 'OFF'} sent.\n","ok")
        else: self._tprint(f"  Unknown: {cmd}. Type help.\n","err")

    def _cli_status(self):
        def cb(cmd, pl):
            if cmd == MSP_STATUS and len(pl) >= 6:
                cyc = struct.unpack_from('<H', pl, 0)[0]
                self.after(0, lambda: self._tprint(
                    f"  cycle_time  = {cyc} µs  ({1e6/max(1,cyc):.0f} Hz)\n"
                    f"  armed       = {'YES' if self.armed else 'NO'}\n"
                    f"  mav_rate    = {self._mav.rx_rate:.0f} msg/s\n"
                    f"  msp_conn    = {'YES' if self._msp.connected else 'NO'}\n", "val"))
            else:
                self.after(0, lambda: self._tprint("  (no MSP response)\n","err"))
        self._msp.request(MSP_STATUS, cb=cb)

    # PID name → (axis_index, p/i/d index)
    _PID_MAP = {f"{a}_{k}": (ai, ki)
                for ai, a in enumerate(PID_AXIS_NAMES[:3])
                for ki, k in enumerate(["p","i","d"])}

    def _cli_get(self, name=None):
        def cb(cmd, pl):
            pids = dec_msp_pid(pl)
            if not pids:
                self.after(0, lambda: self._tprint("  (no response)\n","err")); return
            lines = []
            for ai, an in enumerate(PID_AXIS_NAMES[:3]):
                P, I, D = pids[ai]
                for k, v in [("p",P),("i",I),("d",D)]:
                    key = f"{an}_{k}"
                    if name is None or name == key:
                        lines.append(f"  {key:<14} = {v}\n")
            if not lines: lines.append(f"  unknown: {name}\n")
            self.after(0, lambda l=lines: [self._tprint(x,"val") for x in l])
        self._msp.request(MSP_PID, cb=cb)

    def _cli_dump(self):
        def cb(cmd, pl):
            pids = dec_msp_pid(pl)
            if not pids:
                self.after(0, lambda: self._tprint("  (no response)\n","err")); return
            lines = ["# PID dump:\n"]
            for ai, an in enumerate(PID_AXIS_NAMES):
                P, I, D = pids[ai]
                lines.append(f"  {an:<8}  P={P:3d}  I={I:3d}  D={D:3d}\n")
            self.after(0, lambda l=lines: [self._tprint(x,"val") for x in l])
        self._msp.request(MSP_PID, cb=cb)

    def _cli_set(self, name, val):
        if name not in self._PID_MAP:
            self._tprint(f"  Unknown: {name}\n","err"); return
        try:   ival = int(float(val))
        except ValueError:
            self._tprint(f"  Bad value: {val}\n","err"); return

        def read_cb(cmd, pl):
            pids = dec_msp_pid(pl)
            if not pids:
                self.after(0, lambda: self._tprint("  (no response)\n","err")); return
            ai, ki = self._PID_MAP[name]
            lst = [list(x) for x in pids]; lst[ai][ki] = ival
            new_pids = [tuple(x) for x in lst]
            payload  = enc_msp_set_pid(new_pids)
            def write_cb(c2, p2):
                self.pids = new_pids
                self.after(0, lambda: self._tprint(f"  {name} = {ival}  ✓\n","ok"))
            self._msp.request(MSP_SET_PID, payload, write_cb)

        self._msp.request(MSP_PID, cb=read_cb)

    def _toggle_alt_hold(self):
        self._alt_hold = not self._alt_hold
        val = 1.0 if self._alt_hold else 0.0
        self._mav.send(pkt_param_set("FC_ALT_EN", val, self._seq()))
        state = "ON" if self._alt_hold else "OFF"
        self._tprint(f"  Alt hold {state} sent.\n", "ok")

    def _cli_save(self):
        self._tprint("  Saving...\n","dim")
        def cb(c, p): self.after(0, lambda: self._tprint("  Saved.\n","ok"))
        self._msp.request(MSP_EEPROM_WRITE, cb=cb)

    # ─────────────────────────────────────────────────────────────────────────
    # 30 Hz refresh loop
    # ─────────────────────────────────────────────────────────────────────────
    def _refresh(self):
        # Header
        if self.armed:
            self._arm_lbl.config(text=" ARMED   ", bg=ARM_ON)
        else:
            self._arm_lbl.config(text=" DISARMED ", bg=ARM_OFF)
        rate = self._mav.rx_rate
        self._mav_lbl.config(
            text=f"MAVLink {rate:.0f}msg/s",
            fg=BAR_OK if rate>20 else (BAR_WARN if rate>5 else BAR_ERR))
        self._msp_lbl.config(
            text=f"MSP {'✔' if self._msp.connected else '✘'}",
            fg=BAR_OK if self._msp.connected else BAR_ERR)

        tab = self._active
        if tab == "RECEIVER": self._upd_receiver()
        elif tab == "MOTORS": self._upd_motors()
        elif tab == "SENSORS": self._upd_sensors()
        elif tab == "TUNING": self._upd_tuning()
        # CLI is event-driven

        self.after(33, self._refresh)


if __name__ == "__main__":
    Dashboard().mainloop()

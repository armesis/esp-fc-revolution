#!/usr/bin/env python3
"""
Joystick Monitor — tkinter UI + MAVLink MANUAL_CONTROL UDP sender for esp-fc SITL.
No external dependencies.
"""

import socket
import struct
import threading
import time
import tkinter as tk
from tkinter import font as tkfont

DEVICE   = "/dev/input/js0"
UDP_HOST = "127.0.0.1"
UDP_PORT = 14560
UDP_HZ   = 50

# Linux joystick event: u32 time, s16 value, u8 type, u8 number
JS_EVENT_FMT  = "IhBB"
JS_EVENT_SIZE = struct.calcsize(JS_EVENT_FMT)
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS   = 0x02
JS_EVENT_INIT   = 0x80

MAX_BUTTONS = 16

# (label, raw_hw_axis_index)
# axis 2 is a phantom Z-axis driven by both sticks — omitted intentionally
CHANNELS = [
    ("Yaw",      0),
    ("Throttle", 1),
    ("Roll",     3),
    ("Pitch",    4),
]

# hw axis → channel index
HW_TO_CHANNEL = {hw: ch for ch, (_, hw) in enumerate(CHANNELS)}

# ── MAVLink v1 helpers ────────────────────────────────────────────────────────

def _x25_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc

def _manual_control_packet(x: int, y: int, z: int, r: int,
                            seq: int, buttons: int = 0) -> bytes:
    """
    MAVLink v1 MANUAL_CONTROL (ID 69, CRC extra 243).
      x = roll   -1000..+1000
      y = pitch  -1000..+1000
      z = thrust    0..+1000
      r = yaw    -1000..+1000
    Sender: sysid=255 (GCS), compid=190. Target=0 (broadcast).
    """
    payload  = struct.pack('<hhhh HB', x, y, z, r, buttons, 0)
    header   = bytes([len(payload), seq & 0xFF, 255, 190, 69])
    crc      = _x25_crc(header + payload + bytes([243]))
    return bytes([0xFE]) + header + payload + struct.pack('<H', crc)

def _command_long_packet(command: int, param1: float, seq: int,
                          target_sys: int = 1, target_comp: int = 1) -> bytes:
    """
    MAVLink v1 COMMAND_LONG (ID 76, CRC extra 152).
    Used for MAV_CMD_COMPONENT_ARM_DISARM (400): param1=1.0 arm, 0.0 disarm.
    """
    payload = struct.pack('<7fHBBB',
                          param1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                          command, target_sys, target_comp, 0)
    header = bytes([len(payload), seq & 0xFF, 255, 190, 76])
    crc    = _x25_crc(header + payload + bytes([152]))
    return bytes([0xFE]) + header + payload + struct.pack('<H', crc)

# ── Colours ───────────────────────────────────────────────────────────────────
BG          = "#2d2a2e"
PANEL       = "#19181a"
ACCENT      = "#78dce8"
BAR_IDLE    = "#403e41"
BAR_POS     = "#a9dc76"
BAR_NEG     = "#fc9867"
TEXT_DIM    = "#939293"
TEXT_BRIGHT = "#fcfcfa"
BTN_OFF     = "#403e41"
BTN_ON      = "#ffd866"
UDP_OK      = "#a9dc76"
UDP_ERR     = "#ff6188"

W, H = 680, 420


class JoystickMonitor(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Joystick Monitor  —  " + DEVICE)
        self.configure(bg=BG)
        self.resizable(True, True)
        self.geometry(f"{W}x{H}")

        n = len(CHANNELS)
        self.axis_values   = [0.0]   * n
        self.axis_seen     = [False] * n
        self.button_values = [False] * MAX_BUTTONS
        self.button_seen   = [False] * MAX_BUTTONS

        # Plain-bool mirror of invert checkboxes — safe to read from UDP thread
        self.invert_flags  = [False] * n
        self._udp_seq      = 0
        self.armed         = False   # toggled by button 0 or GUI button
        # Expo curve — written from main thread, read from UDP thread (CPython atomic)
        self.expo          = 0.0    # 0=linear … 1=strong correction
        self.deadband      = 0.05   # fraction of full-scale treated as centre

        self._build_ui()
        self._start_reader()
        self._start_udp_sender()
        self.after(30, self._refresh)

    # ── helpers ───────────────────────────────────────────────────────────────

    def _output(self, ch: int) -> float:
        """Raw axis value with inversion applied, clamped to [-1, +1]."""
        v = self.axis_values[ch]
        return max(-1.0, min(1.0, -v if self.invert_flags[ch] else v))

    def _curve(self, v: float) -> int:
        """Apply deadband + expo power law. Input [-1,+1] → output [-1000,+1000]."""
        sign = 1 if v >= 0 else -1
        v = abs(v)
        if v < self.deadband:
            return 0
        v = (v - self.deadband) / (1.0 - self.deadband)
        v = v ** (4.0 - 3.0 * self.expo)   # gamma: 4 (strong) … 1 (linear)
        return int(sign * min(1000, v * 1000))

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        mono = tkfont.Font(family="Monospace", size=10)

        tk.Label(self, text="JOYSTICK MONITOR", bg=BG, fg=TEXT_BRIGHT,
                 font=tkfont.Font(family="Monospace", size=13, weight="bold")
                 ).pack(pady=(14, 2))
        tk.Label(self, text=DEVICE, bg=BG, fg=TEXT_DIM, font=mono
                 ).pack(pady=(0, 10))

        # ── Axes panel ───────────────────────────────────────────────────────
        axes_frame = tk.Frame(self, bg=PANEL, bd=0, highlightthickness=1,
                              highlightbackground=ACCENT)
        axes_frame.pack(padx=20, fill="x")

        tk.Label(axes_frame, text="  AXES", bg=PANEL, fg=TEXT_DIM,
                 font=mono, anchor="w").pack(fill="x", padx=8, pady=(6, 4))

        self.axis_canvases = []
        self.axis_val_lbls = []
        self.axis_inverted = []

        BAR_W   = 380
        BAR_H   = 16
        TOTAL_H = 30

        for ch, (label, hw) in enumerate(CHANNELS):
            row = tk.Frame(axes_frame, bg=PANEL)
            row.pack(fill="x", padx=10, pady=2)

            tk.Label(row, text=f"[{hw}] {label}", bg=PANEL, fg=TEXT_DIM,
                     font=mono, width=13, anchor="w").pack(side="left")

            cv = tk.Canvas(row, width=BAR_W, height=TOTAL_H,
                           bg=BAR_IDLE, bd=0, highlightthickness=0)
            cv.pack(side="left", padx=8, expand=True)
            cx = BAR_W // 2
            cv.create_line(cx, 0, cx, TOTAL_H, fill=ACCENT, width=1)
            cv.create_rectangle(cx, (TOTAL_H - BAR_H) // 2,
                                 cx, (TOTAL_H + BAR_H) // 2,
                                 fill=BAR_POS, outline="", tags="bar")

            val_lbl = tk.Label(row, text=" 0.000", bg=PANEL, fg=TEXT_BRIGHT,
                               font=mono, width=7, anchor="w")
            val_lbl.pack(side="left")

            inv_var = tk.BooleanVar(value=False)
            inv_var.trace_add("write",
                              lambda *_, i=ch: self._sync_invert(i))
            tk.Checkbutton(row, text="REV", variable=inv_var,
                           bg=PANEL, fg=TEXT_DIM, selectcolor=ACCENT,
                           activebackground=PANEL, activeforeground=TEXT_BRIGHT,
                           font=mono, bd=0, highlightthickness=0,
                           ).pack(side="left", padx=(6, 0))

            self.axis_canvases.append((cv, cx, BAR_W, TOTAL_H, BAR_H))
            self.axis_val_lbls.append(val_lbl)
            self.axis_inverted.append(inv_var)

        # ── Buttons panel ────────────────────────────────────────────────────
        btn_frame = tk.Frame(self, bg=PANEL, bd=0, highlightthickness=1,
                             highlightbackground=ACCENT)
        btn_frame.pack(padx=20, pady=(10, 0), fill="x")

        tk.Label(btn_frame, text="  BUTTONS", bg=PANEL, fg=TEXT_DIM,
                 font=mono, anchor="w").pack(fill="x", padx=8, pady=(6, 4))

        grid = tk.Frame(btn_frame, bg=PANEL)
        grid.pack(padx=10, pady=(0, 10))

        self.btn_widgets = []
        for i in range(MAX_BUTTONS):
            b = tk.Label(grid, text=f"B{i:02d}", bg=BTN_OFF, fg=TEXT_DIM,
                         font=mono, width=4, relief="flat", bd=0,
                         padx=4, pady=3)
            b.grid(row=i // 8, column=i % 8, padx=3, pady=3)
            self.btn_widgets.append(b)

        # ── Expo / Deadband ──────────────────────────────────────────────────
        curve_frame = tk.Frame(self, bg=PANEL, bd=0, highlightthickness=1,
                               highlightbackground=ACCENT)
        curve_frame.pack(padx=20, pady=(10, 0), fill="x")

        tk.Label(curve_frame, text="  CURVE  (roll / pitch / yaw — throttle always linear)",
                 bg=PANEL, fg=TEXT_DIM, font=mono, anchor="w"
                 ).pack(fill="x", padx=8, pady=(6, 4))

        for attr, label, from_, to in [
            ("expo",     "Expo",     0.0,  1.0),
            ("deadband", "Deadband", 0.0,  0.20),
        ]:
            row = tk.Frame(curve_frame, bg=PANEL)
            row.pack(fill="x", padx=10, pady=(0, 4))
            tk.Label(row, text=label, bg=PANEL, fg=TEXT_DIM, font=mono,
                     width=10, anchor="w").pack(side="left")
            var = tk.DoubleVar(value=getattr(self, attr))
            var.trace_add("write", lambda *_, a=attr, v=var: setattr(self, a, v.get()))
            tk.Scale(row, variable=var, from_=from_, to=to,
                     resolution=(to - from_) / 100, orient="horizontal",
                     length=300, showvalue=True, digits=3,
                     bg=PANEL, fg=TEXT_DIM, troughcolor=BAR_IDLE,
                     highlightthickness=0, activebackground=ACCENT
                     ).pack(side="left", padx=4)

        # ── Status bar ───────────────────────────────────────────────────────
        status_row = tk.Frame(self, bg=BG)
        status_row.pack(side="bottom", fill="x", padx=20, pady=6)

        self.js_status_var  = tk.StringVar(value="Connecting…")
        self.udp_status_var = tk.StringVar(value=f"UDP → {UDP_HOST}:{UDP_PORT}  @{UDP_HZ}Hz  …")

        tk.Label(status_row, textvariable=self.js_status_var,
                 bg=BG, fg=TEXT_DIM, font=mono, anchor="w"
                 ).pack(side="left", expand=True, fill="x")
        self.udp_lbl = tk.Label(status_row, textvariable=self.udp_status_var,
                                bg=BG, fg=UDP_OK, font=mono, anchor="e")
        self.udp_lbl.pack(side="right")

        # ARM toggle button — click or press joystick button 0
        self.arm_btn = tk.Button(
            status_row, text=" DISARMED ", font=tkfont.Font(family="Monospace", size=10, weight="bold"),
            bg=UDP_ERR, fg=TEXT_BRIGHT, activebackground=UDP_ERR, activeforeground=TEXT_BRIGHT,
            relief="flat", bd=0, padx=6, pady=2,
            command=self._toggle_arm,
        )
        self.arm_btn.pack(side="right", padx=(0, 10))

    def _sync_invert(self, ch: int):
        self.invert_flags[ch] = self.axis_inverted[ch].get()

    def _toggle_arm(self):
        self.armed = not self.armed
        self._send_arm_cmd(self.armed)

    def _send_arm_cmd(self, arm: bool):
        """Send MAV_CMD_COMPONENT_ARM_DISARM (400). Reuses the persistent UDP socket."""
        pkt = _command_long_packet(400, 1.0 if arm else 0.0, self._udp_seq)
        self._udp_seq = (self._udp_seq + 1) & 0xFF
        sock = getattr(self, '_udp_sock', None)
        if sock is None:
            # sender thread not started yet — fall back to a one-shot socket
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.sendto(pkt, (UDP_HOST, UDP_PORT))
                s.close()
            except Exception:
                pass
            return
        try:
            sock.sendto(pkt, (UDP_HOST, UDP_PORT))
        except Exception:
            pass

    # ── Joystick reader thread ────────────────────────────────────────────────

    def _start_reader(self):
        threading.Thread(target=self._read_loop, daemon=True).start()

    def _read_loop(self):
        try:
            with open(DEVICE, "rb") as f:
                self.js_status_var.set(f"Joystick  connected  ·  {DEVICE}")
                while True:
                    raw = f.read(JS_EVENT_SIZE)
                    if len(raw) < JS_EVENT_SIZE:
                        break
                    _, value, etype, number = struct.unpack(JS_EVENT_FMT, raw)
                    etype &= ~JS_EVENT_INIT

                    if etype == JS_EVENT_AXIS:
                        ch = HW_TO_CHANNEL.get(number)
                        if ch is not None:
                            self.axis_values[ch] = value / 32767.0
                            self.axis_seen[ch]   = True

                    elif etype == JS_EVENT_BUTTON and number < MAX_BUTTONS:
                        self.button_values[number] = bool(value)
                        self.button_seen[number]   = True

        except PermissionError:
            self.js_status_var.set(
                f"Permission denied — try: sudo chmod a+r {DEVICE}")
        except FileNotFoundError:
            self.js_status_var.set(f"Device not found: {DEVICE}")
        except Exception as e:
            self.js_status_var.set(f"Joystick error: {e}")

    # ── UDP sender thread ─────────────────────────────────────────────────────

    def _start_udp_sender(self):
        threading.Thread(target=self._udp_loop, daemon=True).start()

    def _udp_loop(self):
        sock      = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp_sock = sock   # expose to _send_arm_cmd so it reuses same port
        interval  = 1.0 / UDP_HZ
        sent      = 0
        errors    = 0
        t_next    = time.monotonic()
        prev_btn0 = False           # for rising-edge arm toggle detection

        while True:
            # ── Arm/disarm via joystick button 0 (rising edge) ───────────────
            btn0 = self.button_values[0]
            if btn0 and not prev_btn0:
                self._toggle_arm()
            prev_btn0 = btn0

            # Channel indices: 0=Yaw, 1=Throttle, 2=Roll, 3=Pitch
            # Expo curve applied to roll/pitch/yaw; throttle stays linear
            r = self._curve(self._output(2))                     # yaw
            z = int((self._output(1) + 1.0) / 2.0 * 1000)      # throttle 0-1000
            x = self._curve(self._output(0))                     # roll
            y = self._curve(self._output(3))                     # pitch

            # Build button bitmask from first 16 physical buttons
            buttons = sum(1 << i for i in range(MAX_BUTTONS)
                          if self.button_values[i])

            pkt = _manual_control_packet(x, y, z, r, self._udp_seq, buttons)
            self._udp_seq = (self._udp_seq + 1) & 0xFF

            try:
                sock.sendto(pkt, (UDP_HOST, UDP_PORT))
                sent += 1
                if sent % UDP_HZ == 0:   # update label once per second
                    self.udp_status_var.set(
                        f"UDP → {UDP_HOST}:{UDP_PORT}  @{UDP_HZ}Hz  "
                        f"tx:{sent}")
                    self.udp_lbl.config(fg=UDP_OK)
            except Exception as e:
                errors += 1
                self.udp_status_var.set(f"UDP error: {e}")
                self.udp_lbl.config(fg=UDP_ERR)

            t_next += interval
            sleep_for = t_next - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)

    # ── UI refresh (main thread) ──────────────────────────────────────────────

    def _refresh(self):
        for ch, (cv, cx, bw, th, bh) in enumerate(self.axis_canvases):
            v = self._output(ch)
            x1 = cx
            x2 = cx + int(v * (bw // 2 - 2))
            if x2 < x1:
                x1, x2 = x2, x1
            cv.coords("bar", x1, (th - bh) // 2, x2, (th + bh) // 2)
            cv.itemconfig("bar", fill=BAR_POS if v >= 0 else BAR_NEG)
            self.axis_val_lbls[ch].config(
                text=f"{v:+.3f}",
                fg=TEXT_BRIGHT if self.axis_seen[ch] else TEXT_DIM)

        for i, bw in enumerate(self.btn_widgets):
            if self.button_seen[i]:
                bw.config(bg=BTN_ON  if self.button_values[i] else BTN_OFF,
                          fg=TEXT_BRIGHT if self.button_values[i] else TEXT_DIM)

        # Update ARM button appearance
        if self.armed:
            self.arm_btn.config(text=" ARMED   ", bg=UDP_OK)
        else:
            self.arm_btn.config(text=" DISARMED ", bg=UDP_ERR)

        self.after(30, self._refresh)


if __name__ == "__main__":
    JoystickMonitor().mainloop()

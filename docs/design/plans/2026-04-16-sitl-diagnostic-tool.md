# SITL Diagnostic Tool Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add PID telemetry to the FC firmware and extend `sitl_dashboard.py` with a TUNING tab (setpoint-vs-actual graphs) and fixed per-motor control with time-series motor graphs.

**Architecture:** Firmware emits 8 new `NAMED_VALUE_FLOAT` MAVLink packets at 50 Hz (rate/angle setpoints + PID outputs) via the existing baro telemetry pattern. Dashboard receives them in `_on_mav()` and renders them in a new scrollable TUNING tab. Motor test is rewired from the broken `MANUAL_CONTROL` path to `MSP_SET_MOTOR` (cmd 214), which already exists in the FC and writes directly to `output.disarmed[]` when disarmed.

**Tech Stack:** C++17 (FC firmware, CMake build), Python 3 + tkinter (dashboard), MAVLink v2 UDP, MSP v1 serial/PTY.

---

## File Map

| File | Change |
|---|---|
| `lib/Espfc/src/ModelState.h` | Add `lastPidTelemetryUs` to `MavlinkState` |
| `lib/Espfc/src/Mavlink/MavlinkManager.h` | Add `PID_TELEMETRY_INTERVAL_US` constant |
| `lib/Espfc/src/Mavlink/MavlinkManager.cpp` | Add 8-signal telemetry block in `publish()` |
| `sitl_dashboard.py` | All dashboard changes (state, routing, TUNING tab, Motors tab) |

---

## Task 1: Add `lastPidTelemetryUs` field and interval constant

**Files:**
- Modify: `lib/Espfc/src/ModelState.h` (around line 259 — end of `MavlinkState` struct)
- Modify: `lib/Espfc/src/Mavlink/MavlinkManager.h` (around line 78 — constants block)

- [ ] **Step 1: Add timestamp field to `MavlinkState`**

Open `lib/Espfc/src/ModelState.h`. Find the `MavlinkState` struct (line ~242). Add the new field after `lastBaroTelemetryUs`:

```cpp
  uint32_t lastBaroTelemetryUs = 0;
  uint32_t lastPidTelemetryUs = 0;   // ← add this line
```

- [ ] **Step 2: Add interval constant to `MavlinkManager.h`**

Open `lib/Espfc/src/Mavlink/MavlinkManager.h`. Find the constants block (line ~78). Add after `BARO_TELEMETRY_INTERVAL_US`:

```cpp
  static constexpr uint32_t BARO_TELEMETRY_INTERVAL_US = 100000; // 10 Hz
  static constexpr uint32_t PID_TELEMETRY_INTERVAL_US  =  20000; // 50 Hz  ← add
```

- [ ] **Step 3: Build to verify no compile errors**

```bash
cmake --build build -j
```

Expected: build succeeds, `build/espfc_sitl` produced. No new warnings.

- [ ] **Step 4: Commit**

```bash
git add lib/Espfc/src/ModelState.h lib/Espfc/src/Mavlink/MavlinkManager.h
git commit -m "feat(mavlink): add lastPidTelemetryUs timestamp and 50 Hz interval constant"
```

---

## Task 2: Emit PID telemetry in `MavlinkManager::publish()`

**Files:**
- Modify: `lib/Espfc/src/Mavlink/MavlinkManager.cpp` (around line 883 — after the baro block, before the actuator block)

The baro block ends at line ~882 (`_model.state.mavlink.lastBaroTelemetryUs = now;`). The actuator block starts at line ~885. Insert the new PID block between them.

`state.setpoint.rate[]` is in **rad/s** — multiply by `Utils::toDeg(1.0f)` to convert to dps.
`state.setpoint.angle` is a `VectorFloat` — index with `[AXIS_ROLL]` / `[AXIS_PITCH]`, also in rad.
`state.output.ch[]` is the pre-mixer normalized output per axis, range −1..1.

- [ ] **Step 1: Add the PID telemetry block**

Open `lib/Espfc/src/Mavlink/MavlinkManager.cpp`. Locate the line:

```cpp
  if(_model.state.mavlink.actuatorIntervalUs == 0) return;
```

Insert the following block **immediately before** that line:

```cpp
  if((now - _model.state.mavlink.lastPidTelemetryUs) >= PID_TELEMETRY_INTERVAL_US)
  {
    NamedValueFloatMessage nvf;
    nvf.timeBootMs = now / 1000u;

    const float toDeg = Utils::toDeg(1.0f);

    std::strncpy(nvf.name, "RRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_ROLL] * toDeg;
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "PRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_PITCH] * toDeg;
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "YRATE_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.rate[AXIS_YAW] * toDeg;
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "ROLL_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.angle[AXIS_ROLL] * toDeg;
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "PITCH_SP", sizeof(nvf.name));
    nvf.value = _model.state.setpoint.angle[AXIS_PITCH] * toDeg;
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "RPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_ROLL];
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "PPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_PITCH];
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    std::strncpy(nvf.name, "YPID_OUT", sizeof(nvf.name));
    nvf.value = _model.state.output.ch[AXIS_YAW];
    { size_t fl = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame)); if(fl > 0) stream.write(frame, fl); }

    _model.state.mavlink.lastPidTelemetryUs = now;
  }
```

- [ ] **Step 2: Build**

```bash
cmake --build build -j
```

Expected: clean build, no new errors or warnings.

- [ ] **Step 3: Smoke test — verify packets appear on the wire**

In one terminal:
```bash
./build/espfc_sitl
```

In another:
```bash
python3 - <<'EOF'
import socket, struct, time
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 14550))
sock.setblocking(False)
start = time.monotonic()
while time.monotonic() - start < 5:
    try:
        data, _ = sock.recvfrom(4096)
        for i, b in enumerate(data):
            if b == 0xFD and i+10 < len(data):
                mid = data[i+7] | (data[i+8]<<8) | (data[i+9]<<16)
                if mid == 251:
                    plen = data[i+1]
                    payload = data[i+10:i+10+plen]
                    if len(payload) >= 18:
                        val = struct.unpack_from('<f', payload, 4)[0]
                        name = payload[8:18].rstrip(b'\x00').decode()
                        print(f"NVF: {name} = {val:.3f}")
    except BlockingIOError:
        time.sleep(0.01)
EOF
```

Expected: output contains lines like:
```
NVF: RRATE_SP = 0.000
NVF: PRATE_SP = 0.000
NVF: YRATE_SP = 0.000
NVF: ROLL_SP = 0.000
NVF: PITCH_SP = 0.000
NVF: RPID_OUT = 0.000
NVF: PPID_OUT = 0.000
NVF: YPID_OUT = 0.000
```

Values will be near 0.0 since the SITL is not flying. That is expected.

- [ ] **Step 4: Commit**

```bash
git add lib/Espfc/src/Mavlink/MavlinkManager.cpp
git commit -m "feat(mavlink): emit rate/angle setpoints and PID outputs at 50 Hz via NAMED_VALUE_FLOAT"
```

---

## Task 3: Dashboard — state fields, NVF routing, new constants

**Files:**
- Modify: `sitl_dashboard.py`

All dashboard changes are in this one file. This task adds the data plumbing only — no UI yet.

- [ ] **Step 1: Add `MSP_SET_MOTOR` constant and encoder**

Open `sitl_dashboard.py`. Find the MSP command IDs block (around line 33):

```python
MSP_EEPROM_WRITE = 250
```

Add after it:

```python
MSP_EEPROM_WRITE = 250
MSP_SET_MOTOR    = 214
```

Then find the `enc_msp_set_pid` function (around line 179). Add after it:

```python
def enc_msp_set_motor(us_list):
    """8 × uint16 little-endian; pads unused channels to 1000."""
    vals = (list(us_list) + [1000] * 8)[:8]
    return struct.pack('<8H', *vals)
```

- [ ] **Step 2: Add new state fields to `Dashboard.__init__()`**

Find the shared state block (around line 305, near `self.armed`). Add after `self.baro_target = 0.0`:

```python
        self.baro_target = 0.0

        # PID telemetry (from NAMED_VALUE_FLOAT at 50 Hz)
        self.rrate_sp = 0.0; self.prate_sp = 0.0; self.yrate_sp = 0.0
        self.roll_sp  = 0.0; self.pitch_sp = 0.0
        self.rpid_out = 0.0; self.ppid_out = 0.0; self.ypid_out = 0.0
```

- [ ] **Step 3: Extend `_on_mav()` to route new NVF names**

Find `_on_mav()` (around line 332). Find the `elif mid == 251:` branch. It currently ends after routing `ALT_TARGET`. Extend it:

```python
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
```

- [ ] **Step 4: Add `"TUNING"` to tab list**

Find `_build_tabs()` (around line 389). Find:

```python
        for name in ["RECEIVER", "MOTORS", "SENSORS", "CLI"]:
```

Change to:

```python
        for name in ["RECEIVER", "MOTORS", "SENSORS", "TUNING", "CLI"]:
```

Do the same for the second loop that builds frames a few lines below it (also `["RECEIVER", "MOTORS", "SENSORS", "CLI"]`).

Then add the build call inside `_build_tabs()`, after `self._build_sensors(...)`:

```python
        self._build_sensors(self._tab_frames["SENSORS"])
        self._build_tuning(self._tab_frames["TUNING"])   # ← add
        self._build_cli(self._tab_frames["CLI"])
```

Add a stub method anywhere (will be replaced in Task 6):

```python
    def _build_tuning(self, p):
        tk.Label(p, text="TUNING — coming soon", bg=BG, fg=LO,
                 font=self._fl).pack(expand=True)

    def _upd_tuning(self):
        pass
```

And in `_refresh()`, add the tuning update case:

```python
        elif tab == "TUNING": self._upd_tuning()
```

- [ ] **Step 5: Run dashboard and verify no crash**

```bash
python3 sitl_dashboard.py
```

Expected: dashboard opens, a "TUNING" tab appears between SENSORS and CLI, clicking it shows "TUNING — coming soon". No exceptions in the terminal.

- [ ] **Step 6: Commit**

```bash
git add sitl_dashboard.py
git commit -m "feat(dashboard): add MSP_SET_MOTOR encoder, PID telemetry state, TUNING tab stub"
```

---

## Task 4: Add motor output time-series graph to Motors tab

**Files:**
- Modify: `sitl_dashboard.py`

`mot_norm[0..3]` contains normalised motor outputs in the range −1..1 (from `HIL_ACTUATOR_CONTROLS`). For display we shift to 0..1: `(v + 1.0) / 2.0`.

- [ ] **Step 1: Add graph storage attribute**

In `Dashboard.__init__()`, after the `self._mav` / `self._msp` thread lines, add:

```python
        self._motor_g = None   # set by _build_motors
```

- [ ] **Step 2: Add the graph to `_build_motors()`**

Open `_build_motors()` (around line 496). The method starts with:

```python
    def _build_motors(self, p):
        outer = tk.Frame(p, bg=BG); outer.pack(fill="both", expand=True, padx=18, pady=14)
```

Insert a graph panel **before** the `outer` frame is packed (i.e., at the very top of the method, after `outer` is created but before any child packing):

```python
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
```

- [ ] **Step 3: Push values in `_upd_motors()`**

Find `_upd_motors()` (around line 637). At the top of the method, before the existing for-loop, add:

```python
    def _upd_motors(self):
        if self._motor_g is not None:
            self._motor_g.push(*[(v + 1.0) / 2.0 for v in self.mot_norm])
            self._motor_g.redraw()
        # ... existing code continues unchanged
```

- [ ] **Step 4: Run and verify**

```bash
python3 sitl_dashboard.py
```

Switch to the Motors tab. Expected: a graph panel appears at the top with 4 flat lines near 0. If the SITL is running and the drone is armed, the lines should move.

- [ ] **Step 5: Commit**

```bash
git add sitl_dashboard.py
git commit -m "feat(dashboard): add per-motor time-series graph to Motors tab"
```

---

## Task 5: Replace motor test panel with working per-motor sliders

**Files:**
- Modify: `sitl_dashboard.py`

The existing "right column" of `_build_motors()` (`right = tk.LabelFrame(outer, text="  Motor Test  ", ...)`) contains the broken Master+bias+`MANUAL_CONTROL` logic. Replace it entirely.

Key behaviour:
- Sliders only active when: propellers removed **and** FC disarmed **and** test enabled
- Each slider change sends `MSP_SET_MOTOR` (cmd 214) via the MSP thread
- Auto-disable on arm: checked in `_upd_motors()` each refresh tick
- Disable sends `MSP_SET_MOTOR` with all channels = 1000 to stop motors

- [ ] **Step 1: Remove old motor test attributes from `__init__()`**

In `Dashboard.__init__()`, delete these lines (if they exist as explicit fields — they may just live in the widget closure):

```python
        self._alt_hold   = False   # keep this — it's for baro, not motors
```

No attribute deletions needed — all old state is in the widget variables (`_safe_var`, `_test_var`, `_master`, `_bias_vars`, etc.) which will be replaced by new widget variables below.

- [ ] **Step 2: Replace the right panel in `_build_motors()`**

Find and **delete** everything from:
```python
        # Right column: test panel
        right = tk.LabelFrame(outer, text="  Motor Test  ", ...
```
through to the end of `_build_motors()`.

Replace with:

```python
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
```

- [ ] **Step 3: Replace old motor test methods**

Delete `_on_safety`, `_on_test_toggle`, `_set_test_state`, `_on_master`, `_send_test` (the old ones).

Replace with:

```python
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
                self._tprint_motor("Motor test blocked: FC is ARMED. Disarm first.\n")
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
        self._set_motor_sliders("disabled")
        # reset all disarmed outputs to minCommand
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor([1000]*4))

    def _on_all_motors(self):
        if not self._test_var.get():
            return
        v = self._master_us.get()
        for mv in self._motor_vars:
            mv.set(v)

    def _send_motor_test(self):
        if not self._test_var.get():
            return
        us = [v.get() for v in self._motor_vars]
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor(us))

    def _reset_motor_test(self):
        self._master_us.set(1000)
        for v in self._motor_vars:
            v.set(1000)
        self._msp.request(MSP_SET_MOTOR, enc_msp_set_motor([1000]*4))

    def _tprint_motor(self, txt):
        # No CLI access here — just print to stderr for now
        import sys; print(txt, file=sys.stderr, end="")
```

- [ ] **Step 4: Add auto-disable on arm in `_upd_motors()`**

At the top of `_upd_motors()`, after the motor graph push, add:

```python
        # Auto-disable motor test if FC arms while test is active
        if self._test_var.get() and self.armed:
            self._disable_motor_test()
```

- [ ] **Step 5: Run and verify**

```bash
python3 sitl_dashboard.py
```

1. Open Motors tab. Verify old Master+bias sliders are gone.
2. Check "propellers removed" — test checkbox becomes enabled.
3. While dashboard shows DISARMED: enable test. Verify per-motor sliders become active.
4. Move M0 slider. Check terminal where `espfc_sitl` is running — no crash.
5. Arm the drone. Verify test auto-disables and sliders go grey.

- [ ] **Step 6: Commit**

```bash
git add sitl_dashboard.py
git commit -m "fix(dashboard): replace broken MANUAL_CONTROL motor test with MSP_SET_MOTOR per-motor sliders"
```

---

## Task 6: Build TUNING tab — rate and angle graphs

**Files:**
- Modify: `sitl_dashboard.py` — replace `_build_tuning()` stub and `_upd_tuning()` stub

The TUNING tab wraps its content in a scrollable canvas because 8 graphs × ~140px each exceeds the 800px window height.

`self.attitude` is a 6-tuple `(roll_rad, pitch_rad, yaw_rad, rollrate_rads, pitchrate_rads, yawrate_rads)` populated by `_on_mav()` for msg 30.

- [ ] **Step 1: Replace `_build_tuning()` stub**

Delete the stub `_build_tuning()` method. Replace with:

```python
    def _build_tuning(self, p):
        # Scrollable canvas so all graphs fit regardless of window height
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
        # Enable mousewheel scrolling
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
```

- [ ] **Step 2: Replace `_upd_tuning()` stub**

Delete the stub `_upd_tuning()`. Replace with:

```python
    def _upd_tuning(self):
        import math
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
```

- [ ] **Step 3: Run and verify**

```bash
python3 sitl_dashboard.py
```

1. Click the TUNING tab. Expected: scrollable panel with three groups — "Rate Loop", "Angle Loop", "PID Outputs" — each with labelled graphs.
2. Scroll down with mouse wheel. All 8 graphs should be reachable.
3. If SITL is running and bridge is active: move the drone in the sim. Rate and angle graphs should show live data with the setpoint (orange) and actual (coloured) lines diverging during motion.

- [ ] **Step 4: Commit**

```bash
git add sitl_dashboard.py
git commit -m "feat(dashboard): add TUNING tab with rate/angle setpoint-vs-actual and PID output graphs"
```

---

## Task 7: End-to-end integration test

**No new files.** This task verifies the full stack works together with the SITL and Gazebo bridge.

- [ ] **Step 1: Build firmware**

```bash
cmake --build build -j
```

Expected: clean build.

- [ ] **Step 2: Launch SITL stack**

```bash
bash sim/launch_all.sh --mode autoarm
```

Wait ~10 seconds for Gazebo to start and the drone to arm.

- [ ] **Step 3: Launch dashboard**

In a second terminal:

```bash
python3 sitl_dashboard.py
```

- [ ] **Step 4: Verify TUNING tab**

Click TUNING tab. With the drone armed and hovering:
- Rate graphs: orange (setpoint) and coloured (actual) lines should be near each other but not identical — that's the PID error.
- Angle graphs: both lines near 0 deg for a stable hover.
- PID output graphs: small non-zero values, oscillating around 0 if stable.

- [ ] **Step 5: Verify motor graph**

Click Motors tab. Motor output history graph at the top should show 4 lines at ~0.5–0.6 (hover thrust), roughly equal for a stable hover.

- [ ] **Step 6: Verify motor test**

1. Disarm the drone (DISARM button in the header).
2. Check "propellers removed", enable test.
3. Move M0 slider to 1200. The motor output history graph M0 line should jump.
4. Reset all to 1000. Slider resets, motors go idle.

- [ ] **Step 7: Commit if any fixups were needed**

```bash
git add -p   # stage only intentional fixups
git commit -m "fix(dashboard): integration fixups from end-to-end test"
```

If no fixups needed, skip this step.

---

## Self-Review Notes

**Spec coverage:**
- ✅ FC telemetry: 8 NAMED_VALUE_FLOAT signals at 50 Hz — Task 1 + 2
- ✅ `lastPidTelemetryUs` in `MavlinkState` — Task 1
- ✅ TUNING tab with scrollable canvas — Task 6
- ✅ Rate setpoint vs actual graphs (roll/pitch/yaw) — Task 6
- ✅ Angle setpoint vs actual graphs (roll/pitch) — Task 6
- ✅ PID output graphs — Task 6
- ✅ Motor output time-series graph on Motors tab — Task 4
- ✅ Per-motor independent sliders via `MSP_SET_MOTOR` — Task 5
- ✅ Auto-disable motor test on arm — Task 5
- ✅ All-motors master convenience slider — Task 5
- ✅ Dashboard state + NVF routing — Task 3

**Type consistency:**
- `enc_msp_set_motor` defined in Task 3, used in Task 5: signature matches `([1000]*4)` → 8 bytes payload.
- `_make_tuning_graph` returns `(RollingGraph, list[Label])` — consumed by `_upd_tuning()` as `graph.push(...)` / `lbls[i].config(...)`. Consistent.
- `self._motor_g` initialised to `None` in `__init__`, guarded with `if self._motor_g is not None` in `_upd_motors()`. Safe.
- `MSP_SET_MOTOR = 214` — matches `MspProcessor.cpp` line 1324. Confirmed.

#!/usr/bin/env python3
"""Headless closed-loop SITL scenarios for altitude hold.

Runs `espfc_sitl` as a subprocess and plays the part of the simulator: streams
MAVLink HIL_SENSOR in, reads HIL_ACTUATOR_CONTROLS out, and integrates a
vertical point-mass model in between. No Gazebo, no GUI, no graphics stack —
it runs anywhere the SITL binary builds, which makes it usable in CI.

SCOPE, and it matters: this rig models the **vertical axis only**. The aircraft
is always level, torques are ignored, and the four motor commands are averaged
into a single collective thrust. It therefore exercises the altitude estimator,
the cascaded altitude controller, the arming path and the MAVLink transport —
and it exercises none of the attitude or rate control. A green run here says
altitude hold works; it says nothing about whether the aircraft flies.

Physics
    T          = T_max * mean(motor command in [0,1]),  T_max = 2*m*g
                 so a hover sits at a mean command of 0.5
    a          = T/m - g                  inertial, positive up
    specific   = T/m                      what a level accelerometer reads on Z
    z         += v*dt ; v += a*dt         with a hard floor at z = 0

Usage
    python3 tools/sitl_scenario.py                      # run all scenarios
    python3 tools/sitl_scenario.py --scenario hold      # run one
    python3 tools/sitl_scenario.py --csv out.csv        # dump the trace
"""

import argparse
import math
import os
import random
import socket
import subprocess
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink is required: pip install pymavlink")


REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SITL_BIN = os.path.join(REPO, "build", "espfc_sitl")

GRAVITY = 9.80665
MASS_KG = 1.0
THRUST_MAX_N = 2.0 * MASS_KG * GRAVITY   # hover at mean motor command 0.5
SENSOR_HZ = 250.0
RC_HZ = 50.0
GROUND_PRESSURE_ALT = 137.0              # non-zero, to catch reference bugs

RC_MID = 1500
RC_ARM_AUX = 1800


class Vehicle:
    """Vertical point mass with a hard floor."""

    def __init__(self, baro_noise=0.0):
        self.z = 0.0
        self.v = 0.0
        self.thrust = 0.0
        self.baro_noise = baro_noise
        self.armed = False

    def step(self, dt):
        accel = self.thrust / MASS_KG - GRAVITY
        self.v += accel * dt
        self.z += self.v * dt
        if self.z <= 0.0:
            self.z = 0.0
            if self.v < 0.0:
                self.v = 0.0
        return accel

    @property
    def specific_force_z(self):
        """What a level accelerometer measures on its Z axis, in m/s^2."""
        if self.z <= 0.0 and self.thrust < MASS_KG * GRAVITY:
            return GRAVITY          # sitting on the ground, normal force
        return self.thrust / MASS_KG

    def baro_alt(self):
        n = random.gauss(0.0, self.baro_noise) if self.baro_noise > 0 else 0.0
        return GROUND_PRESSURE_ALT + self.z + n


class Sitl:
    def __init__(self, port=14561, verbose=False):
        self.port = port
        self.verbose = verbose
        self.proc = None
        self.mav = None

    def __enter__(self):
        env = dict(os.environ)
        env["ESPFC_SITL_UDP_BIND"] = str(self.port)
        env["ESPFC_SITL_MSP_LINK"] = f"/tmp/espfc_msp_scenario_{self.port}"
        self.proc = subprocess.Popen(
            [SITL_BIN],
            env=env,
            stdout=subprocess.DEVNULL if not self.verbose else None,
            stderr=subprocess.DEVNULL if not self.verbose else None,
        )
        time.sleep(0.5)
        if self.proc.poll() is not None:
            raise RuntimeError(f"espfc_sitl exited immediately (rc={self.proc.returncode})")
        self.mav = mavutil.mavlink_connection(
            f"udpout:127.0.0.1:{self.port}", source_system=255, source_component=1
        )
        return self

    def __exit__(self, *exc):
        try:
            if self.mav:
                self.mav.close()
        finally:
            if self.proc and self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()

    def send_sensor(self, t_us, accel_z, pressure_alt):
        # Sea-level pressure model, only pressure_alt is actually consumed.
        abs_pressure = 1013.25 * math.exp(-pressure_alt / 8434.5)
        self.mav.mav.hil_sensor_send(
            t_us,
            0.0, 0.0, accel_z,        # xacc yacc zacc  (specific force, m/s^2)
            0.0, 0.0, 0.0,            # gyro rad/s
            0.4, 0.0, 0.2,            # mag gauss
            abs_pressure, 0.0, pressure_alt, 20.0,
            0x1FFF, 0,
        )

    def send_rc(self, throttle_us, arm_aux_us):
        self.mav.mav.rc_channels_send(
            0, 8,
            RC_MID, RC_MID, throttle_us, RC_MID,
            arm_aux_us, 1000, 1000, 1000,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            255,
        )

    def arm(self, arm=True):
        self.mav.mav.command_long_send(
            1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0 if arm else 0.0, 0, 0, 0, 0, 0, 0,
        )

    def takeoff(self, relative_altitude_m):
        self.mav.mav.command_long_send(
            1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, float(relative_altitude_m),
        )

    def set_param(self, name, value):
        self.mav.mav.param_set_send(
            1, 1, name.encode("ascii"), float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )

    def drain(self):
        """Read everything pending. Returns (motor_mean, armed, named_values)."""
        motors = None
        armed = None
        named = {}
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "HIL_ACTUATOR_CONTROLS":
                cmds = [(c + 1.0) * 0.5 for c in msg.controls[:4]]
                motors = sum(cmds) / 4.0
                armed = bool(msg.mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "NAMED_VALUE_FLOAT":
                named[msg.name.strip("\x00")] = msg.value
        return motors, armed, named


def run(scenario, duration, script, baro_noise=0.0, csv_path=None, verbose=False,
        events=None):
    """Play `script(t, vehicle)` -> (throttle_us, arm_aux_us, params) over `duration`.

    `events` is an optional list of `(t, fn)`; each `fn(sitl)` fires once, on the
    first step at or after `t`. Commands that are not sticks or parameters —
    MAV_CMD_NAV_TAKEOFF, for one — go here.
    """
    vehicle = Vehicle(baro_noise=baro_noise)
    trace = []
    pending = sorted(events or [], key=lambda e: e[0])

    with Sitl(verbose=verbose) as sitl:
        dt = 1.0 / SENSOR_HZ
        start = time.perf_counter()
        next_rc = 0.0
        sent_params = set()
        motor_mean = 0.0
        armed = False
        named = {}

        while True:
            t = time.perf_counter() - start
            if t >= duration:
                break

            throttle_us, arm_aux_us, params = script(t, vehicle)

            for key, value in params.items():
                if key not in sent_params:
                    sitl.set_param(key, value)
                    sent_params.add(key)

            while pending and t >= pending[0][0]:
                pending.pop(0)[1](sitl)

            vehicle.thrust = THRUST_MAX_N * motor_mean if armed else 0.0
            vehicle.step(dt)

            sitl.send_sensor(int(t * 1e6), vehicle.specific_force_z, vehicle.baro_alt())
            if t >= next_rc:
                next_rc = t + 1.0 / RC_HZ
                sitl.send_rc(throttle_us, arm_aux_us)
                sitl.arm(arm_aux_us >= RC_ARM_AUX)

            new_motor, new_armed, new_named = sitl.drain()
            if new_motor is not None:
                motor_mean = new_motor
            if new_armed is not None:
                armed = new_armed
            named.update(new_named)

            trace.append({
                "t": t,
                "z": vehicle.z,
                "v": vehicle.v,
                "motor": motor_mean,
                "armed": int(armed),
                "alt_est": named.get("ALT_EST", float("nan")),
                "vz_est": named.get("VZ_EST", float("nan")),
                "alt_target": named.get("ALT_TARGET", float("nan")),
            })

            elapsed = time.perf_counter() - start - t
            if elapsed < dt:
                time.sleep(dt - elapsed)

    if csv_path:
        import csv as _csv
        with open(csv_path, "w", newline="") as fh:
            writer = _csv.DictWriter(fh, fieldnames=list(trace[0].keys()))
            writer.writeheader()
            writer.writerows(trace)
        print(f"  trace written to {csv_path}")

    return trace


def window(trace, t0, t1):
    return [r for r in trace if t0 <= r["t"] < t1]


# --------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------

def scenario_estimator(csv_path=None, verbose=False):
    """Estimator only: no arming. Height and climb rate must track the truth."""

    def script(t, vehicle):
        return RC_MID, 1000, {}

    trace = run("estimator", 8.0, script, csv_path=csv_path, verbose=verbose)

    tail = window(trace, 5.0, 8.0)
    est = [r["alt_est"] for r in tail if not math.isnan(r["alt_est"])]
    vz = [r["vz_est"] for r in tail if not math.isnan(r["vz_est"])]

    problems = []
    if not est:
        problems.append("no ALT_EST telemetry received")
    else:
        worst = max(abs(e) for e in est)
        print(f"  sitting on the ground: |ALT_EST| max {worst:.3f} m")
        if worst > 0.30:
            problems.append(f"ALT_EST drifted to {worst:.3f} m while stationary")
    if not vz:
        problems.append("no VZ_EST telemetry received")
    else:
        worst = max(abs(v) for v in vz)
        print(f"  sitting on the ground: |VZ_EST| max {worst:.3f} m/s")
        if worst > 0.30:
            problems.append(f"VZ_EST reached {worst:.3f} m/s while stationary")
    return problems


def scenario_arm(csv_path=None, verbose=False):
    """Arming over MAVLink must reach the motors."""

    def script(t, vehicle):
        return RC_MID, (RC_ARM_AUX if t > 4.0 else 1000), {}

    trace = run("arm", 9.0, script, csv_path=csv_path, verbose=verbose)

    before = window(trace, 2.0, 4.0)
    after = window(trace, 6.0, 9.0)
    problems = []
    if any(r["armed"] for r in before):
        problems.append("armed before the arm command was sent")
    if not any(r["armed"] for r in after):
        problems.append("never armed after the arm command")
    else:
        first = next(r["t"] for r in after if r["armed"])
        print(f"  armed at t={first:.2f}s (requested at 4.00s)")
    return problems


def scenario_boot(csv_path=None, verbose=False):
    """Safety: nothing may arm or spin the motors without an arm request.

    Every AUX channel boots at its 1500 neutral, which is inside the default
    ARM range, so this catches the FC arming itself in the window before
    RX-loss detection engages (issue S5).
    """

    def script(t, vehicle):
        return S_RC_MID_LOW_THROTTLE, 1000, {}   # never request arming

    trace = run("boot", 4.0, script, csv_path=csv_path, verbose=verbose)

    problems = []
    armed_rows = [r for r in trace if r["armed"]]
    spun = [r for r in trace if r["motor"] > 0.01]

    if armed_rows:
        t0, t1 = armed_rows[0]["t"], armed_rows[-1]["t"]
        problems.append(f"armed without a request, t={t0:.3f}s..{t1:.3f}s "
                        f"({len(armed_rows)} samples)")
    else:
        print("  never armed without a request")

    if spun:
        worst = max(r["motor"] for r in spun)
        problems.append(f"motors commanded to {worst:.3f} while disarmed")
    else:
        print("  motors stayed at idle throughout")

    return problems


def scenario_hold(csv_path=None, verbose=False):
    """The real test: climb on the stick, then hold when it re-centres."""

    def script(t, vehicle):
        if t < 4.0:
            return RC_MID, 1000, {}
        if t < 6.0:
            return RC_MID, RC_ARM_AUX, {"FC_ALT_EN": 1.0}
        if t < 13.0:
            return 1800, RC_ARM_AUX, {}     # stick up: raise the target
        return RC_MID, RC_ARM_AUX, {}       # centre: hold

    trace = run("hold", 30.0, script, csv_path=csv_path, verbose=verbose)

    climb = window(trace, 12.0, 13.0)
    hold = window(trace, 20.0, 30.0)
    problems = []

    if not climb or not hold:
        return ["scenario produced no usable window"]

    peak = max(r["z"] for r in climb)
    print(f"  altitude at end of climb: {peak:.2f} m")
    if peak < 1.0:
        problems.append(f"did not climb (reached only {peak:.2f} m)")

    heights = [r["z"] for r in hold]
    mean = sum(heights) / len(heights)
    drift = heights[-1] - heights[0]
    spread = max(heights) - min(heights)
    rms = math.sqrt(sum((h - mean) ** 2 for h in heights) / len(heights))
    print(f"  hold: mean {mean:.2f} m, drift {drift:+.2f} m, spread {spread:.2f} m, RMS {rms:.3f} m")

    if mean < 0.5:
        problems.append(f"sank to the ground during hold (mean {mean:.2f} m)")
    if abs(drift) > 1.5:
        problems.append(f"drifted {drift:+.2f} m over the 10 s hold")
    if rms > 0.75:
        problems.append(f"hold RMS error {rms:.3f} m is too loose")

    # The estimator must agree with the truth it is being fed.
    err = [abs(r["alt_est"] - r["z"]) for r in hold if not math.isnan(r["alt_est"])]
    if err:
        print(f"  estimator vs truth: max error {max(err):.3f} m")
        if max(err) > 0.5:
            problems.append(f"estimator disagreed with truth by {max(err):.3f} m")
    else:
        problems.append("no ALT_EST telemetry during hold")

    return problems


def scenario_noise(csv_path=None, verbose=False):
    """Same as hold, with a noisy barometer."""

    def script(t, vehicle):
        if t < 4.0:
            return RC_MID, 1000, {}
        if t < 6.0:
            return RC_MID, RC_ARM_AUX, {"FC_ALT_EN": 1.0}
        if t < 13.0:
            return 1800, RC_ARM_AUX, {}
        return RC_MID, RC_ARM_AUX, {}

    trace = run("noise", 30.0, script, baro_noise=0.15, csv_path=csv_path, verbose=verbose)

    hold = window(trace, 20.0, 30.0)
    problems = []
    if not hold:
        return ["scenario produced no usable window"]

    heights = [r["z"] for r in hold]
    mean = sum(heights) / len(heights)
    rms = math.sqrt(sum((h - mean) ** 2 for h in heights) / len(heights))
    print(f"  hold with 15 cm baro noise: mean {mean:.2f} m, RMS {rms:.3f} m")
    if mean < 0.5:
        problems.append(f"sank to the ground during hold (mean {mean:.2f} m)")
    if rms > 1.0:
        problems.append(f"hold RMS error {rms:.3f} m is too loose under noise")
    return problems


def _takeoff_trace(name, alt_hold_preset, csv_path=None, verbose=False):
    """Arm on the switch, then MAV_CMD_NAV_TAKEOFF to 4 m and leave it alone.

    `alt_hold_preset` sets FC_ALT_EN *before* the takeoff command. With the two
    controllers of issue A2 in the tree that combination was the failure case:
    the takeoff controller's throttle re-entered altHoldLoop() as a climb-rate
    command, so the target walked upward without bound. Both variants must now
    behave identically.
    """

    def script(t, vehicle):
        if t < 4.0:
            return S_RC_MID_LOW_THROTTLE, 1000, {}
        params = {"FC_ALT_EN": 1.0} if alt_hold_preset else {}
        if t < TAKEOFF_AT_S:
            # Armed, throttle idle, on the ground — where a GCS takeoff starts
            # from. Leaving the stick centred here would lift off on open-loop
            # mid throttle and make "4 m above the takeoff point" ambiguous.
            return S_RC_MID_LOW_THROTTLE, RC_ARM_AUX, params
        # From the command onward the sticks stay centred: guidance is the FC's
        # job, and centre throttle is what the FC synthesizes for itself anyway.
        return RC_MID, RC_ARM_AUX, params

    return run(name, 34.0, script, csv_path=csv_path, verbose=verbose,
               events=[(TAKEOFF_AT_S, lambda sitl: sitl.takeoff(TAKEOFF_TARGET_M))])


def _check_takeoff(trace):
    problems = []
    climb = window(trace, TAKEOFF_AT_S, 20.0)
    hold = window(trace, 24.0, 34.0)

    # MAV_CMD_NAV_TAKEOFF's altitude is relative to the takeoff point, so measure
    # from where the aircraft actually was when the command landed.
    at_command = window(trace, TAKEOFF_AT_S - 0.2, TAKEOFF_AT_S)
    base = at_command[-1]["z"] if at_command else 0.0
    target = base + TAKEOFF_TARGET_M
    if base > 0.5:
        problems.append(f"was already {base:.2f} m up when takeoff was commanded — "
                        f"the scenario is not testing what it claims to")
    if not climb or not hold:
        return ["scenario produced no usable window"]

    peak = max(r["z"] for r in climb)
    print(f"  peak height during climb: {peak:.2f} m (target {target:.2f} m)")
    if peak < target * 0.5:
        problems.append(f"did not climb to the commanded {target:.2f} m "
                        f"(reached only {peak:.2f} m)")

    heights = [r["z"] for r in hold]
    mean = sum(heights) / len(heights)
    drift = heights[-1] - heights[0]
    rms = math.sqrt(sum((h - mean) ** 2 for h in heights) / len(heights))
    err = mean - target
    print(f"  hold: mean {mean:.2f} m (target {target:.2f} m, "
          f"error {err:+.2f} m), drift {drift:+.2f} m, RMS {rms:.3f} m")

    # The A2 assertion. Two controllers fighting produced an unbounded climb, so
    # a bounded, on-target hold is exactly what distinguishes fixed from broken.
    if abs(err) > 0.75:
        problems.append(f"settled {err:+.2f} m from the commanded altitude")
    if abs(drift) > 0.75:
        problems.append(f"drifted {drift:+.2f} m over the 10 s hold — "
                        f"the target is still moving")
    if rms > 0.75:
        problems.append(f"hold RMS error {rms:.3f} m is too loose")

    ceiling = max(r["z"] for r in trace)
    if ceiling > target * 2.5:
        problems.append(f"overshot to {ceiling:.2f} m against a "
                        f"{target:.2f} m target")

    # The FC's own target must agree with what was commanded; if it does not,
    # something is still writing the setpoint behind the controller's back.
    targets = [r["alt_target"] for r in hold if not math.isnan(r["alt_target"])]
    if targets:
        spread = max(targets) - min(targets)
        print(f"  FC target during hold: {targets[-1]:.2f} m, spread {spread:.3f} m")
        if spread > 0.10:
            problems.append(f"FC altitude target moved {spread:.3f} m while holding")
    else:
        problems.append("no ALT_TARGET telemetry during hold")

    return problems


def scenario_takeoff(csv_path=None, verbose=False):
    """Guided takeoff: MAV_CMD_NAV_TAKEOFF climbs to target and holds there."""
    return _check_takeoff(_takeoff_trace("takeoff", False, csv_path, verbose))


def scenario_takeoff_althold(csv_path=None, verbose=False):
    """Guided takeoff with alt hold already enabled — the exact A2 trigger."""
    return _check_takeoff(_takeoff_trace("takeoff_althold", True, csv_path, verbose))


TAKEOFF_TARGET_M = 4.0
TAKEOFF_AT_S = 8.0

S_RC_MID_LOW_THROTTLE = 1000  # throttle stick down, as at power-on


SCENARIOS = {
    "boot": scenario_boot,
    "estimator": scenario_estimator,
    "arm": scenario_arm,
    "hold": scenario_hold,
    "noise": scenario_noise,
    "takeoff": scenario_takeoff,
    "takeoff_althold": scenario_takeoff_althold,
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), action="append",
                    help="run only these scenarios (repeatable)")
    ap.add_argument("--csv", help="write the trace of the last scenario here")
    ap.add_argument("--verbose", action="store_true", help="let the SITL process log to the console")
    args = ap.parse_args()

    if not os.path.exists(SITL_BIN):
        sys.exit(f"{SITL_BIN} not found — build it first:\n"
                 f"  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DESPFC_BUILD_GZ_BRIDGE=OFF\n"
                 f"  cmake --build build -j")

    names = args.scenario or sorted(SCENARIOS)
    failures = {}

    for name in names:
        print(f"\n=== {name} ===")
        try:
            problems = SCENARIOS[name](csv_path=args.csv, verbose=args.verbose)
        except Exception as exc:  # noqa: BLE001 - a crashed scenario is a failed scenario
            problems = [f"scenario raised {type(exc).__name__}: {exc}"]
        if problems:
            failures[name] = problems
            for p in problems:
                print(f"  FAIL: {p}")
        else:
            print("  PASS")

    print("\n" + "=" * 60)
    if failures:
        print(f"FAILED: {len(failures)}/{len(names)} scenarios")
        return 1
    print(f"PASSED: {len(names)}/{len(names)} scenarios")
    return 0


if __name__ == "__main__":
    sys.exit(main())

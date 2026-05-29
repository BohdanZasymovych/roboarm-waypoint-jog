#!/usr/bin/env python3
"""
Per-motor MIT-mode jog + LIVE tuning. Terminal raw input.

JOG — hold key for smooth continuous motion, release to stop:
  m20:q/a   m21:w/s   m22:e/d   m23:r/f   m24:t/g   m25:y/h

  Speed is JOG_SPEED_DEG_SEC (default 20 deg/s), driven by the 100 Hz
  loop — not by OS key-repeat — so motion is perfectly smooth.

SELECT for tuning: 1..6 -> motors 20..25

TUNE the selected motor:
  [  ]  = Kp  fine   (-/+ KP_STEP)
  {  }  = Kp  coarse (-/+ KP_COARSE)
  ;  '  = Kd  fine   (-/+ KD_STEP)
  :  "  = Kd  coarse (-/+ KD_COARSE)
  -  =  = tff -/+ TFF_STEP
  k     = type Kp Kd tff directly (drops to prompt)

GLOBAL:
  o = ENABLE (3 s countdown, then ramp)   p = DISABLE (instant)
  z = all targets -> 0                    i = selected motor status
  I = ALL motors status                   s = save current gains
  n = set current position as zero        x = quit (disables first)

SAFE ENABLE SEQUENCE:
  Press 'o': 3 second countdown prints to the terminal so you have
  time to step back. After the countdown the motors engage softly:
  target starts at STARTUP_DEG and walks to 0 over ENABLE_RAMP_SECS
  while Kp ramps from ENABLE_KP_START to the INIT_GAINS value.
  Press 'p' at any time to abort the countdown or ramp and disable.

Run:
  sudo ip link set can0 up type can bitrate 1000000
  python3 gamepad.py
"""

import math, socket, struct, subprocess, sys, termios, tty, select, threading, time

# ============================ CONFIG ========================================
CAN_IFACE     = "can0"
STEADYWIN_IDS = [20, 21, 22]
DAMIAO_IDS    = [23, 24, 25]

JOG_KEYS = {
    20: ("q", "a"), 21: ("w", "s"), 22: ("e", "d"),
    23: ("r", "f"), 24: ("t", "g"), 25: ("y", "h"),
}
SELECT_KEYS = {str(i+1): mid for i, mid in enumerate(STEADYWIN_IDS + DAMIAO_IDS)}

STREAM_HZ         = 100
JOG_SPEED_DEG_SEC = 10.0   # deg/s while key held
HOLD_TIMEOUT      = 0.12   # s — motion stops this long after key release

KP_STEP   = 2.0
KP_COARSE = 20.0
KD_STEP   = 0.1
KD_COARSE = 0.5
TFF_STEP  = 0.2   # Nm

# ---- SteadyWin MIT-type ranges (sent in 0xF0 config frame) ----------------
SW_POS_MAX_RAD = 95.5
SW_VEL_MAX_RPS = 45.00
SW_T_MAX_NM    = 18.00

# ---- DamiAo MIT ranges — must match PMAX/VMAX/TMAX stored in each motor ---
# Default firmware values from MIT mini-cheetah lineage:
#   P: -12.5 to +12.5 rad   V: -45 to +45 rad/s   T: -18 to +18 Nm
DM_P_MAX = 12.5
DM_V_MAX = 45.0
DM_T_MAX = 18.0

INIT_GAINS = {
    # motor: (Kp,    Kd,   tff_Nm)
    20:      (30.0,  1.5,  0.0),   # J1 base yaw  — no gravity load
    21:      (120.0, 2.5,  0.0),   # J2 shoulder  — heaviest gravity load
    22:      (100.0, 2.0,  0.0),   # J3 elbow
    23:      (20.0,  1.0,  0.0),   # J4 forearm roll
    24:      (30.0,  1.0,  0.0),   # J5 wrist pitch
    25:      (15.0,  0.5,  0.0),   # J6 wrist roll
}

ANGLE_LIMIT_DEG = 180.0

ENABLE_COUNTDOWN_SECS = 3
STARTUP_DEG           = 45.0
ENABLE_RAMP_SECS      = 4.0
ENABLE_KP_START       = 3.0
# ===========================================================================


# ====== SocketCAN — persistent socket for all high-frequency MIT frames ====
# All streaming MIT frames and DamiAo special frames go through this socket
# (one syscall per frame, no subprocess overhead).
# SteadyWin management commands (0xF0 config, 0xCF disable, 0xB1 set-zero)
# use cansend subprocess because they are infrequent one-shots.

_CAN_FRAME_FMT = "=IB3x8s"   # can_id(u32) dlc(u8) pad(3) data(8s) — 16 bytes
_sock = None

def open_socket():
    global _sock
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((CAN_IFACE,))
    s.setblocking(False)
    _sock = s

def sock_send(can_id, data):
    """Send one CAN frame via the persistent raw socket (non-blocking)."""
    frame = struct.pack(_CAN_FRAME_FMT, can_id, len(data), data.ljust(8, b'\x00'))
    try:
        _sock.send(frame)
    except BlockingIOError:
        pass   # TX queue momentarily full — skip; next tick resends
    except OSError as e:
        sys.stderr.write(f"[sock] 0x{can_id:03X}: {e}\r\n")

def cansend_mgmt(can_id, data):
    """One-shot management frame via cansend subprocess (SteadyWin only)."""
    frame_str = f"{can_id:03X}#{data.hex().upper()}"
    try:
        subprocess.run(["cansend", CAN_IFACE, frame_str],
                       check=True, capture_output=True, text=True)
    except subprocess.CalledProcessError as e:
        sys.stderr.write(f"[cansend err] {frame_str}: {e.stderr.strip()}\r\n")
    except FileNotFoundError:
        sys.stderr.write("[cansend err] cansend not found — install can-utils\r\n")


def float_to_uint(x, lo, hi, bits):
    x = max(lo, min(hi, x))
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))

def pack_mit_8bytes(p, v, kp, kd, tff):
    return bytes([
        (p  >> 8) & 0xFF,  p  & 0xFF,
        (v  >> 4) & 0xFF,  ((v  & 0xF) << 4) | ((kp >> 8) & 0xF),
        kp & 0xFF,
        (kd >> 4) & 0xFF,  ((kd & 0xF) << 4) | ((tff >> 8) & 0xF),
        tff & 0xFF,
    ])


class Motor:
    def __init__(self, dev_id, proto, kp, kd, tff):
        self.id, self.proto = dev_id, proto
        self.target_deg = 0.0
        self.dir        = 0
        self.last_press = 0.0
        self.kp, self.kd, self.tff = kp, kd, tff
        self.target_kp  = kp   # restored after the enable ramp


class Jog:
    def __init__(self):
        self.motors = {}
        for mid in STEADYWIN_IDS:
            kp, kd, tff = INIT_GAINS.get(mid, (8.0, 1.0, 0.0))
            self.motors[mid] = Motor(mid, "sw", kp, kd, tff)
        for mid in DAMIAO_IDS:
            kp, kd, tff = INIT_GAINS.get(mid, (8.0, 1.0, 0.0))
            self.motors[mid] = Motor(mid, "dm", kp, kd, tff)

        self.key_map = {}
        for dev_id, (kplus, kminus) in JOG_KEYS.items():
            self.key_map[kplus]  = (dev_id, +1)
            self.key_map[kminus] = (dev_id, -1)

        self.selected       = STEADYWIN_IDS[0]
        self.running        = True
        self.enabled        = False
        self.ramping        = False
        self._cancel_enable = False
        self.lock           = threading.Lock()

    # ====== SteadyWin low-level ============================================

    def sw_ctrl_id(self, d):
        # Custom CAN protocol V3.06b0 p.13: valid MIT frame StdIDs are
        # (0x400|d) and (0x400|0x100|d) — both accepted by the motor.
        return 0x400 | 0x100 | d

    def sw_mgmt_id(self, d):
        # Management commands (0xF0, 0xCF, 0xB1) accepted at (0x100|Dev_addr).
        return 0x100 | d

    def sw_configure_ranges(self, d):
        # 0xF0 command — custom CAN protocol p.12:
        # DLC=7, D[0]=0xF0,
        # D[1:2]=Pos_Max (2u LE, unit 0.1 rad)  → 955  (= 95.5 rad)
        # D[3:4]=Vel_Max (2u LE, unit 0.01 rad/s) → 4500 (= 45.00 rad/s)
        # D[5:6]=T_Max   (2u LE, unit 0.01 Nm)    → 1800 (= 18.00 Nm)
        # Saved to flash. Sent to sw_mgmt_id.
        pos = int(round(SW_POS_MAX_RAD * 10))    # 955
        vel = int(round(SW_VEL_MAX_RPS * 100))   # 4500
        tmx = int(round(SW_T_MAX_NM   * 100))    # 1800
        cansend_mgmt(self.sw_mgmt_id(d),
                     struct.pack("<BHHH", 0xF0, pos, vel, tmx))

    def sw_disable(self, d):
        # 0xCF — custom CAN protocol p.11:
        # Turn off motor output, enter free state. DLC=1, D[0]=0xCF.
        cansend_mgmt(self.sw_mgmt_id(d), bytes([0xCF]))

    def sw_set_zero(self, d):
        # 0xB1 — custom CAN protocol p.6:
        # Save current position as encoder origin (flash). DLC=1.
        cansend_mgmt(self.sw_mgmt_id(d), bytes([0xB1]))

    def sw_mit_send(self, m):
        # MIT streaming frame via raw socket.
        # StdID = sw_ctrl_id (0x400|0x100|d), DLC=8.
        # Motor enters operational (enabled) mode on first received frame
        # after sw_configure_ranges has been sent.
        rad = math.radians(m.target_deg)
        p  = float_to_uint(rad,   -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
        v  = float_to_uint(0.0,   -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12)
        kp = float_to_uint(m.kp,   0.0, 500.0, 12)
        kd = float_to_uint(m.kd,   0.0, 5.0,   12)
        t  = float_to_uint(m.tff, -SW_T_MAX_NM, SW_T_MAX_NM, 12)
        sock_send(self.sw_ctrl_id(m.id), pack_mit_8bytes(p, v, kp, kd, t))

    # ====== DamiAo low-level ===============================================
    #
    # DamiAo motors are based on the MIT mini-cheetah actuator firmware
    # (Ben Katz, https://github.com/bgkatz/motorcontrol /
    #  https://os.mbed.com/users/benkatz/code/HKC_MiniCheetah/).
    # The firmware recognises three 8-byte "special frames" by detecting
    # all-0xFF in bytes 0-6, then branching on byte 7:
    #
    #   0xFF×7 + 0xFC  → enter MOTOR_MODE (enable)
    #   0xFF×7 + 0xFD  → enter REST_MODE  (disable)
    #   0xFF×7 + 0xFE  → ZeroPosition()   (set encoder zero, saved to flash)
    #
    # Source: onMsgReceived() in HKC_MiniCheetah/main.cpp:
    #   if(data[7]==0xFC) state = MOTOR_MODE
    #   if(data[7]==0xFD) state = REST_MODE
    #   if(data[7]==0xFE) spi.ZeroPosition()
    #
    # Best practices from dfki-ric-underactuated-lab/canmotorlib.py:
    #   - before enable:  send set_zero first to prevent initial kick
    #   - before disable: send a zero-torque MIT frame first, then 0xFD
    #
    # All three special frames are sent directly to the motor's CAN ID
    # via the raw socket.

    def dm_enable(self, d):
        # Special frame 0xFF×7+0xFC — enter MOTOR_MODE.
        # Sent directly to the motor's CAN ID (= ESC_ID configured on motor).
        sock_send(d, bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]))

    def dm_disable(self, d):
        # Best practice (canmotorlib.py): send a zero-torque MIT frame first
        # so the motor does not remember a non-zero command and lurch on the
        # next enable. Then send the REST_MODE special frame.
        p  = float_to_uint(0.0, -DM_P_MAX, DM_P_MAX, 16)
        v  = float_to_uint(0.0, -DM_V_MAX, DM_V_MAX, 12)
        kp = float_to_uint(0.0,  0.0, 500.0, 12)
        kd = float_to_uint(0.0,  0.0, 5.0,   12)
        t  = float_to_uint(0.0, -DM_T_MAX, DM_T_MAX, 12)
        sock_send(d, pack_mit_8bytes(p, v, kp, kd, t))
        time.sleep(0.01)
        # Special frame 0xFF×7+0xFD — enter REST_MODE (disable).
        sock_send(d, bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]))

    def dm_set_zero(self, d):
        # Special frame 0xFF×7+0xFE — ZeroPosition().
        # Saves current encoder position as origin to flash.
        # Motor needs ~1.5 s to complete the save (canmotorlib.py: set_zero_sleep=1.5).
        sock_send(d, bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE]))

    def dm_mit_send(self, m):
        # MIT streaming frame via raw socket.
        # Frame CAN ID = motor's configured ESC_ID (= m.id).
        # Source: MIT firmware — if(state==MOTOR_MODE) unpack_cmd(); pack_reply(); send.
        rad = math.radians(m.target_deg)
        p  = float_to_uint(rad,   -DM_P_MAX, DM_P_MAX, 16)
        v  = float_to_uint(0.0,   -DM_V_MAX, DM_V_MAX, 12)
        kp = float_to_uint(m.kp,   0.0, 500.0, 12)
        kd = float_to_uint(m.kd,   0.0, 5.0,   12)
        t  = float_to_uint(m.tff, -DM_T_MAX, DM_T_MAX, 12)
        sock_send(m.id, pack_mit_8bytes(p, v, kp, kd, t))

    # ====== Enable / disable / ramp ========================================

    def _do_enable(self):
        """Background thread: countdown → hardware init → smooth position ramp."""

        # ── Countdown (cancellable with 'p') ──────────────────────────────
        for remaining in range(ENABLE_COUNTDOWN_SECS, 0, -1):
            if self._cancel_enable:
                sys.stdout.write("enable cancelled\r\n"); return
            sys.stdout.write(f"  enabling in {remaining}...\r\n")
            for _ in range(10):
                if self._cancel_enable:
                    sys.stdout.write("enable cancelled\r\n"); return
                time.sleep(0.1)

        if self._cancel_enable:
            sys.stdout.write("enable cancelled\r\n"); return

        # ── Set ramp initial conditions before any frame hits the motors ──
        with self.lock:
            for m in self.motors.values():
                m.target_kp  = m.kp        # save tuned final Kp
                m.target_deg = STARTUP_DEG  # start target away from zero
                m.kp         = ENABLE_KP_START  # very soft at first

        # ── Hardware init per motor ────────────────────────────────────────
        for m in self.motors.values():
            if self._cancel_enable:
                sys.stdout.write("enable cancelled\r\n"); return

            if m.proto == "sw":
                # SteadyWin: send 0xF0 range config, then first MIT frame
                # which transitions the motor into operational (enabled) mode.
                self.sw_configure_ranges(m.id)
                time.sleep(0.01)
                self.sw_mit_send(m)

            else:
                # DamiAo: send 0xFF×7+0xFC enable frame, then first MIT frame.
                # The enable frame puts firmware into MOTOR_MODE.
                # The MIT frame is then immediately processed.
                self.dm_enable(m.id)
                time.sleep(0.01)
                self.dm_mit_send(m)

        self.enabled = True
        self.ramping = True
        sys.stdout.write(
            f"ENABLED — ramping {STARTUP_DEG:.0f}° → 0° "
            f"over {ENABLE_RAMP_SECS}s\r\n"
        )

        # ── Smooth ramp: target STARTUP_DEG→0, Kp soft→full ──────────────
        steps = int(ENABLE_RAMP_SECS * STREAM_HZ)
        dt    = 1.0 / STREAM_HZ
        for step in range(steps + 1):
            if not self.running or not self.enabled or self._cancel_enable:
                break
            t = step / steps
            s = t * t * (3.0 - 2.0 * t)   # smooth-step: slow start, slow end
            with self.lock:
                for m in self.motors.values():
                    if m.dir == 0:   # don't fight an active jog keypress
                        m.target_deg = STARTUP_DEG * (1.0 - s)
                    m.kp = ENABLE_KP_START + (m.target_kp - ENABLE_KP_START) * s
            time.sleep(dt)

        # Snap to exact final Kp values (eliminates float drift)
        with self.lock:
            self.ramping = False
            for m in self.motors.values():
                m.kp = m.target_kp
        if self.enabled and not self._cancel_enable:
            sys.stdout.write("ramp complete — full stiffness\r\n")

    def enable_all(self):
        if self.enabled:
            sys.stdout.write("already enabled\r\n"); return
        self._cancel_enable = False
        sys.stdout.write(
            f"ENABLE in {ENABLE_COUNTDOWN_SECS}s — press 'p' to cancel\r\n"
        )
        threading.Thread(target=self._do_enable, daemon=True).start()

    def disable_all(self):
        self._cancel_enable = True
        self.ramping        = False
        for m in self.motors.values():
            if m.proto == "sw":
                self.sw_disable(m.id)
            else:
                self.dm_disable(m.id)
        self.enabled = False
        sys.stdout.write("DISABLED all\r\n")

    # ====== Utilities ======================================================

    def set_zero_all(self):
        """Save current physical position as encoder zero on all motors."""
        sys.stdout.write("Setting zero — hold still for 2s...\r\n")
        for m in self.motors.values():
            if m.proto == "sw":
                # SteadyWin: 0xB1 via custom CAN protocol
                self.sw_set_zero(m.id)
            else:
                # DamiAo: 0xFF×7+0xFE special frame; needs ~1.5s to save
                self.dm_set_zero(m.id)
            time.sleep(0.005)
        # Reset software targets to match the new zero
        with self.lock:
            for m in self.motors.values():
                m.target_deg = 0.0
        # Wait for DamiAo flash write to complete (canmotorlib uses 1.5s)
        time.sleep(1.5)
        sys.stdout.write("SET ZERO: encoder origin saved on all motors\r\n")

    def zero_all(self):
        """Software only: move all position targets to 0°."""
        with self.lock:
            for m in self.motors.values():
                m.target_deg = 0.0
        msg = "all targets -> 0"
        if self.ramping:
            msg += "  (ramp position overridden; Kp ramp continues)"
        sys.stdout.write(msg + "\r\n")

    def print_status(self):
        m = self.motors[self.selected]
        sys.stdout.write(
            f"[m{self.selected} {m.proto}] target={m.target_deg:+7.2f}deg "
            f"Kp={m.kp:6.2f} Kd={m.kd:5.2f} tff={m.tff:+5.2f}Nm\r\n"
        )

    def print_status_all(self):
        sys.stdout.write("=" * 64 + "\r\n")
        for mid in sorted(self.motors):
            m = self.motors[mid]
            sel = " <-" if mid == self.selected else ""
            sys.stdout.write(
                f"  m{mid} {m.proto}  target={m.target_deg:+7.2f}deg "
                f"Kp={m.kp:6.2f} Kd={m.kd:5.2f} tff={m.tff:+5.2f}Nm{sel}\r\n"
            )
        sys.stdout.write("=" * 64 + "\r\n")

    def save_gains(self):
        sys.stdout.write("\r\n# --- current gains (paste into INIT_GAINS) ---\r\n")
        sys.stdout.write("INIT_GAINS = {\r\n")
        for mid in sorted(self.motors):
            m = self.motors[mid]
            sys.stdout.write(
                f"    {mid}:      ({m.kp:.1f}, {m.kd:.2f}, {m.tff:.2f}),\r\n"
            )
        sys.stdout.write("}\r\n\r\n")

    def prompt_direct_entry(self, fd, old_tty):
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
        try:
            m = self.motors[self.selected]
            print(f"\r\nSelected m{self.selected}  "
                  f"current: Kp={m.kp} Kd={m.kd} tff={m.tff}")
            line = input(
                "Enter 'Kp Kd tff' (space-separated, blank to cancel): "
            ).strip()
            if not line:
                print("[k] cancelled"); return
            parts = line.split()
            if len(parts) != 3:
                print("[k] need 3 numbers"); return
            kp, kd, tff = (float(x) for x in parts)
            with self.lock:
                m.kp  = max(0.0,   min(500.0, kp))
                m.kd  = max(0.0,   min(5.0,   kd))
                m.tff = max(-50.0, min(50.0,  tff))
            print(f"[k] m{self.selected}: Kp={m.kp} Kd={m.kd} tff={m.tff}")
        except (EOFError, KeyboardInterrupt):
            print("\r\n[k] cancelled")
        except ValueError as e:
            print(f"[k] parse error: {e}")
        finally:
            tty.setraw(fd)

    # ====== 100 Hz stream loop =============================================

    def loop(self):
        dt           = 1.0 / STREAM_HZ
        deg_per_tick = JOG_SPEED_DEG_SEC / STREAM_HZ   # 0.2° at 20 deg/s

        while self.running:
            now = time.time()
            with self.lock:
                if self.enabled:
                    for m in self.motors.values():
                        # Advance target while key is held; stop on timeout
                        if m.dir != 0:
                            if (now - m.last_press) < HOLD_TIMEOUT:
                                nt = m.target_deg + m.dir * deg_per_tick
                                if ANGLE_LIMIT_DEG is not None:
                                    nt = max(-ANGLE_LIMIT_DEG,
                                             min(ANGLE_LIMIT_DEG, nt))
                                m.target_deg = nt
                            else:
                                m.dir = 0
                        if m.proto == "sw":
                            self.sw_mit_send(m)
                        else:
                            self.dm_mit_send(m)
            time.sleep(dt)

    # ====== Key handler ====================================================

    def handle(self, c):
        cl = c.lower()

        # Jog: record direction + timestamp only.
        # loop() advances target_deg every tick while the key is held.
        if cl in self.key_map:
            dev_id, sign = self.key_map[cl]
            with self.lock:
                m = self.motors[dev_id]
                m.dir        = sign
                m.last_press = time.time()
            return

        if cl in SELECT_KEYS:
            self.selected = SELECT_KEYS[cl]
            self.print_status()
            return

        m = self.motors[self.selected]
        if   c == "[":  m.kp  = max(0.0,   m.kp  - KP_STEP);  self.print_status()
        elif c == "]":  m.kp  = min(500.0, m.kp  + KP_STEP);  self.print_status()
        elif c == ";":  m.kd  = max(0.0,   m.kd  - KD_STEP);  self.print_status()
        elif c == "'":  m.kd  = min(5.0,   m.kd  + KD_STEP);  self.print_status()
        elif c == "-":  m.tff = max(-50.0, m.tff - TFF_STEP);  self.print_status()
        elif c == "=":  m.tff = min(50.0,  m.tff + TFF_STEP);  self.print_status()
        elif c == "{":  m.kp  = max(0.0,   m.kp  - KP_COARSE); self.print_status()
        elif c == "}":  m.kp  = min(500.0, m.kp  + KP_COARSE); self.print_status()
        elif c == ":":  m.kd  = max(0.0,   m.kd  - KD_COARSE); self.print_status()
        elif c == "\"": m.kd  = min(5.0,   m.kd  + KD_COARSE); self.print_status()
        elif cl == "k":
            if hasattr(self, "_tty_fd"):
                self.prompt_direct_entry(self._tty_fd, self._tty_old)
        elif cl == "o": self.enable_all()
        elif cl == "p": self.disable_all()
        elif cl == "z": self.zero_all()
        elif cl == "n": self.set_zero_all()
        elif c  == "i": self.print_status()
        elif c  == "I": self.print_status_all()
        elif cl == "s": self.save_gains()
        elif cl == "x": self.running = False

    # ====== Entry point ====================================================

    def run(self):
        open_socket()
        sys.stdout.write(__doc__ + "\r\n")
        sys.stdout.flush()
        threading.Thread(target=self.loop, daemon=True).start()
        fd  = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        self._tty_fd, self._tty_old = fd, old
        try:
            tty.setraw(fd)
            while self.running:
                r, _, _ = select.select([sys.stdin], [], [], 0.05)
                if r:
                    ch = sys.stdin.read(1)
                    if ch == "\x03":
                        self.running = False
                        break
                    self.handle(ch)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            self.disable_all()
            if _sock:
                _sock.close()
            sys.stdout.write("Bye.\r\n")


if __name__ == "__main__":
    Jog().run()
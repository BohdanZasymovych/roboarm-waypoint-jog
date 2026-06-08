#!/usr/bin/env python3
"""
Per-motor MIT-mode jog + LIVE tuning. Terminal raw input.

Fixes Applied:
  1. Velocity Feedforward: Injects the actual jog speed into the MIT command to stop spring-dragging.
  2. 200Hz Upgraded Loop: Doubles the resolution of the manual jog.
  3. CAN RX Flushing: Prevents the OS buffer from filling with MIT status replies.
  4. Absolute Time Tracking: Uses time.monotonic() to eliminate OS scheduling lag.

JOG — hold key for smooth continuous motion, release to stop:
  m20:q/a   m21:w/s   m22:e/d   m23:r/f   m24:t/g   m25:y/h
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

STREAM_HZ         = 200    # Upgraded to 200Hz
JOG_SPEED_DEG_SEC = 15.0   # deg/s while key held
HOLD_TIMEOUT      = 0.12   # s — motion stops this long after key release

KP_STEP   = 2.0
KP_COARSE = 20.0
KD_STEP   = 0.1
KD_COARSE = 0.5
TFF_STEP  = 0.2   # Nm

SW_POS_MAX_RAD = 95.5
SW_VEL_MAX_RPS = 45.00
SW_T_MAX_NM    = 18.00

DM_P_MAX_RAD = 12.5
DM_V_MAX_RPS = 45.0
DM_T_MAX_NM  = 18.0

INIT_GAINS = {
    20: ( 30.0, 1.5, 0.0),   
    21: (100.0, 2.5, 0.0),   
    22: (100.0, 2.0, 0.0),   
    23: ( 20.0, 1.0, 0.0),   
    24: ( 30.0, 1.0, 0.0),   
    25: ( 15.0, 0.5, 0.0),   
}

ANGLE_LIMIT_DEG = 180.0

ENABLE_COUNTDOWN_SECS = 8
STARTUP_DEG           = 45.0
ENABLE_RAMP_SECS      = 4.0
ENABLE_KP_START       = 3.0
# ===========================================================================


_CAN_FRAME_FMT = "=IB3x8s"   
_sock = None

def open_socket():
    global _sock
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((CAN_IFACE,))
    s.setblocking(False)
    _sock = s

def flush_can_rx():
    global _sock
    if not _sock: return
    while True:
        try:
            _sock.recvfrom(16)
        except BlockingIOError:
            break

def sock_send(can_id, data):
    global _sock
    frame = struct.pack(_CAN_FRAME_FMT, can_id, len(data), data.ljust(8, b'\x00'))
    for _ in range(5):
        try:
            _sock.send(frame)
            return
        except BlockingIOError:
            time.sleep(0.0002)

def cansend_mgmt(can_id, data):
    frame_str = f"{can_id:03X}#{data.hex().upper()}"
    try:
        subprocess.run(["cansend", CAN_IFACE, frame_str], check=True, capture_output=True, text=True)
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

def precise_sleep(next_tick):
    remaining = next_tick - time.monotonic()
    if remaining > 0.002:
        time.sleep(remaining - 0.001)
    while time.monotonic() < next_tick:
        pass


class Motor:
    def __init__(self, dev_id, proto, kp, kd, tff):
        self.id, self.proto = dev_id, proto
        self.target_deg = 0.0
        self.dir        = 0
        self.last_press = 0.0
        self.kp, self.kd, self.tff = kp, kd, tff
        self.target_kp  = kp   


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

    def sw_ctrl_id(self, d): return 0x400 | 0x100 | d
    def sw_mgmt_id(self, d): return 0x100 | d

    def sw_configure_ranges(self, d):
        pos = int(round(SW_POS_MAX_RAD * 10))
        vel = int(round(SW_VEL_MAX_RPS * 100))
        tmx = int(round(SW_T_MAX_NM   * 100))
        cansend_mgmt(self.sw_mgmt_id(d), struct.pack("<BHHH", 0xF0, pos, vel, tmx))

    def sw_disable(self, d):
        cansend_mgmt(self.sw_mgmt_id(d), bytes([0xCF]))

    def sw_set_zero(self, d):
        cansend_mgmt(self.sw_mgmt_id(d), bytes([0xB1]))

    def sw_mit_send(self, m, vel_deg_s=0.0):
        rad = math.radians(m.target_deg)
        rad_s = math.radians(vel_deg_s)
        p  = float_to_uint(rad,   -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
        v  = float_to_uint(rad_s, -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12)
        kp = float_to_uint(m.kp,   0.0, 500.0, 12)
        kd = float_to_uint(m.kd,   0.0, 5.0,   12)
        t  = float_to_uint(m.tff, -SW_T_MAX_NM, SW_T_MAX_NM, 12)
        sock_send(self.sw_ctrl_id(m.id), pack_mit_8bytes(p, v, kp, kd, t))

    def dm_enable(self, d):
        sock_send(d, bytes([0xFF]*7 + [0xFC]))

    def dm_disable(self, d):
        # Updated to use DM_P_MAX_RAD, DM_V_MAX_RPS, and DM_T_MAX_NM
        p  = float_to_uint(0.0, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
        v  = float_to_uint(0.0, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12)
        kp = float_to_uint(0.0,  0.0, 500.0, 12)
        kd = float_to_uint(0.0,  0.0, 5.0,   12)
        t  = float_to_uint(0.0, -DM_T_MAX_NM, DM_T_MAX_NM, 12)
        sock_send(d, pack_mit_8bytes(p, v, kp, kd, t))
        time.sleep(0.01)
        sock_send(d, bytes([0xFF]*7 + [0xFD]))

    def dm_set_zero(self, d):
        sock_send(d, bytes([0xFF]*7 + [0xFE]))

    def dm_mit_send(self, m, vel_deg_s=0.0):
        rad = math.radians(m.target_deg)
        rad_s = math.radians(vel_deg_s)
        # Updated to use DM_P_MAX_RAD, DM_V_MAX_RPS, and DM_T_MAX_NM
        p  = float_to_uint(rad,   -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
        v  = float_to_uint(rad_s, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12)
        kp = float_to_uint(m.kp,   0.0, 500.0, 12)
        kd = float_to_uint(m.kd,   0.0, 5.0,   12)
        t  = float_to_uint(m.tff, -DM_T_MAX_NM, DM_T_MAX_NM, 12)
        sock_send(m.id, pack_mit_8bytes(p, v, kp, kd, t))

    def _do_enable(self):
        for remaining in range(ENABLE_COUNTDOWN_SECS, 0, -1):
            if self._cancel_enable:
                sys.stdout.write("enable cancelled\r\n"); return
            sys.stdout.write(f"  enabling in {remaining}...\r\n")
            for _ in range(10):
                if self._cancel_enable: return
                time.sleep(0.1)

        if self._cancel_enable: return

        with self.lock:
            for m in self.motors.values():
                m.target_kp  = m.kp        
                m.target_deg = STARTUP_DEG 
                m.kp         = ENABLE_KP_START  

        for m in self.motors.values():
            if self._cancel_enable: return
            if m.proto == "sw":
                self.sw_configure_ranges(m.id)
                time.sleep(0.01)
                self.sw_mit_send(m, vel_deg_s=0.0)
            else:
                self.dm_enable(m.id)
                time.sleep(0.01)
                self.dm_mit_send(m, vel_deg_s=0.0)

        self.enabled = True
        self.ramping = True
        sys.stdout.write(f"ENABLED — ramping {STARTUP_DEG:.0f}° → 0° over {ENABLE_RAMP_SECS}s\r\n")

        steps = int(ENABLE_RAMP_SECS * STREAM_HZ)
        dt    = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        
        for step in range(steps + 1):
            if not self.running or not self.enabled or self._cancel_enable:
                break
            t = step / steps
            s = t * t * (3.0 - 2.0 * t)   
            with self.lock:
                for m in self.motors.values():
                    if m.dir == 0:   
                        m.target_deg = STARTUP_DEG * (1.0 - s)
                    m.kp = ENABLE_KP_START + (m.target_kp - ENABLE_KP_START) * s
            
            next_tick += dt
            if time.monotonic() > next_tick + 0.005:
                next_tick = time.monotonic()
            precise_sleep(next_tick)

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
        sys.stdout.write(f"ENABLE in {ENABLE_COUNTDOWN_SECS}s — press 'p' to cancel\r\n")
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

    def set_zero_all(self):
        sys.stdout.write("Setting zero — hold still for 2s...\r\n")
        for m in self.motors.values():
            if m.proto == "sw": self.sw_set_zero(m.id)
            else:               self.dm_set_zero(m.id)
            time.sleep(0.005)
        with self.lock:
            for m in self.motors.values(): m.target_deg = 0.0
        time.sleep(1.5)
        sys.stdout.write("SET ZERO: encoder origin saved on all motors\r\n")

    def zero_all(self):
        with self.lock:
            for m in self.motors.values(): m.target_deg = 0.0
        sys.stdout.write("all targets -> 0\r\n")

    def print_status(self):
        m = self.motors[self.selected]
        sys.stdout.write(f"[m{self.selected} {m.proto}] target={m.target_deg:+7.2f}deg Kp={m.kp:6.2f} Kd={m.kd:5.2f} tff={m.tff:+5.2f}Nm\r\n")

    def print_status_all(self):
        sys.stdout.write("=" * 64 + "\r\n")
        for mid in sorted(self.motors):
            m = self.motors[mid]
            sel = " <-" if mid == self.selected else ""
            sys.stdout.write(f"  m{mid} {m.proto}  target={m.target_deg:+7.2f}deg Kp={m.kp:6.2f} Kd={m.kd:5.2f} tff={m.tff:+5.2f}Nm{sel}\r\n")
        sys.stdout.write("=" * 64 + "\r\n")

    def save_gains(self):
        sys.stdout.write("\r\n# --- current gains (paste into INIT_GAINS) ---\r\nINIT_GAINS = {\r\n")
        for mid in sorted(self.motors):
            m = self.motors[mid]
            sys.stdout.write(f"    {mid}:      ({m.kp:.1f}, {m.kd:.2f}, {m.tff:.2f}),\r\n")
        sys.stdout.write("}\r\n\r\n")

    def prompt_direct_entry(self, fd, old_tty):
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
        try:
            m = self.motors[self.selected]
            print(f"\r\nSelected m{self.selected}  current: Kp={m.kp} Kd={m.kd} tff={m.tff}")
            line = input("Enter 'Kp Kd tff' (space-separated, blank to cancel): ").strip()
            if not line: return
            parts = line.split()
            if len(parts) != 3: return
            kp, kd, tff = (float(x) for x in parts)
            with self.lock:
                m.kp  = max(0.0,   min(500.0, kp))
                m.kd  = max(0.0,   min(5.0,   kd))
                m.tff = max(-50.0, min(50.0,  tff))
            print(f"[k] m{self.selected}: Kp={m.kp} Kd={m.kd} tff={m.tff}")
        except Exception:
            pass
        finally:
            tty.setraw(fd)

    def loop(self):
        dt           = 1.0 / STREAM_HZ
        deg_per_tick = JOG_SPEED_DEG_SEC / STREAM_HZ   
        next_tick    = time.monotonic()

        while self.running:
            now = time.time()
            with self.lock:
                if self.enabled:
                    for m in self.motors.values():
                        current_vel = 0.0
                        if m.dir != 0:
                            if (now - m.last_press) < HOLD_TIMEOUT:
                                nt = m.target_deg + m.dir * deg_per_tick
                                if ANGLE_LIMIT_DEG is not None:
                                    nt = max(-ANGLE_LIMIT_DEG, min(ANGLE_LIMIT_DEG, nt))
                                m.target_deg = nt
                                # Inject target velocity into the MIT frame to stop spring-dragging
                                current_vel = m.dir * JOG_SPEED_DEG_SEC
                            else:
                                m.dir = 0
                                
                        if m.proto == "sw":
                            self.sw_mit_send(m, vel_deg_s=current_vel)
                        else:
                            self.dm_mit_send(m, vel_deg_s=current_vel)
                            
            flush_can_rx()

            next_tick += dt
            if time.monotonic() > next_tick + 0.005:
                next_tick = time.monotonic()
            precise_sleep(next_tick)

    def handle(self, c):
        cl = c.lower()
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
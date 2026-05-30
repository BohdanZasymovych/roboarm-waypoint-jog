#!/usr/bin/env python3
"""
RoboArm Smooth Trajectory Player (Two-Stage E-Stop Edition)

Fixes applied vs previous version:
  1. Two-Stage Emergency Stop: First Ctrl+C freezes the arm rigidly in mid-air. Second drops it.
  2. Acceleration limit: duration satisfies BOTH max_speed and max_accel.
  3. Timing guard tightened to one tick (5ms) — prevents OS spike jumps.
  4. Blur margin: moving-average only in middle 80% of each segment.
  5. Exact chunk boundary — eliminates micro-steps at segment transitions.
  6. Septic (7th-order) smoothstep replaces quintic for zero-jerk endpoints.
  7. CAPTURE_DELAY_SECS: countdown after [SPACE] before the traverse begins.
  8. CAN RX Flushing: Clears the OS buffer every tick to prevent MIT-mode reply choke.
  9. Absolute Time Interpolation: Prevents backward "extrapolation yanks" during OS lag.
 10. GC Locking: Disables Python Garbage Collection during movement to prevent CPU freezes.
"""

import socket, struct, time, math, csv, sys, argparse, select, termios, tty, json, os, gc

# ============================ CONFIG ========================================
STEADYWIN_IDS = [20, 21, 22]
DAMIAO_IDS    = [23, 24, 25]
ALL_IDS       = STEADYWIN_IDS + DAMIAO_IDS

STREAM_HZ        = 200
ENABLE_RAMP_SECS = 10.0

SW_POS_MAX_RAD = 95.5
SW_VEL_MAX_RPS = 45.00
SW_T_MAX_NM    = 18.00
DM_P_MAX_RAD   = 12.5
DM_V_MAX_RPS   = 45.0
DM_T_MAX_NM    = 18.0

CAPTURE_DELAY_SECS = 3.0

_SEPTIC_VEL_PEAK   = 2.1875
_SEPTIC_ACCEL_PEAK = 7.5132

_MIN_SEGMENT_SECS  = 0.3
# ===========================================================================


def float_to_uint(x, lo, hi, bits):
    x = max(lo, min(hi, x))
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))

def uint_to_float(x_int, p_min, p_max, bits):
    return ((x_int * (p_max - p_min)) / ((1 << bits) - 1.0)) + p_min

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

def septic_s(t):
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    return t4 * (35.0 + t * (-84.0 + t * (70.0 + t * (-20.0))))

def septic_ds(t):
    t2 = t * t
    t3 = t2 * t
    return t3 * (140.0 + t * (-420.0 + t * (420.0 + t * (-140.0))))


class ArmPlayer:
    def __init__(self, iface, csv_file, max_speed):
        self.iface        = iface
        self.csv_file     = csv_file
        self.sock         = None
        self.max_speed    = max_speed
        self.max_accel    = 20.0    
        self.blend_window = 0.06

        self.current_targets = {mid: 0.0 for mid in ALL_IDS}
        self.csv_waypoints   = []

        self.gains = {
            20: (30.0,  1.5,  0.0),
            21: (120.0, 4.0,  0.0),
            22: (100.0, 3.5,  0.0),
            23: (20.0,  1.0,  0.0),
            24: (30.0,  1.0,  0.0),
            25: (15.0,  0.5,  0.0),
        }

        self.load_config()
        self.load_csv(initial=True)

    def load_config(self):
        config_file = "config.json"
        default_config = {
            "max_speed_deg_s":   self.max_speed,
            "max_accel_deg_s2":  self.max_accel,
            "blend_window_secs": self.blend_window,
            "gains": {str(k): list(v) for k, v in self.gains.items()},
        }
        if not os.path.exists(config_file):
            try:
                with open(config_file, "w") as f:
                    json.dump(default_config, f, indent=4)
                sys.stdout.write(f"[i] Created '{config_file}'.\r\n")
            except Exception:
                pass
        try:
            with open(config_file) as f:
                cfg = json.load(f)
            if "max_speed_deg_s"   in cfg: self.max_speed   = float(cfg["max_speed_deg_s"])
            if "max_accel_deg_s2"  in cfg: self.max_accel   = float(cfg["max_accel_deg_s2"])
            if "blend_window_secs" in cfg: self.blend_window = float(cfg["blend_window_secs"])
            if "gains" in cfg:
                for mid_str, vals in cfg["gains"].items():
                    if len(vals) == 3:
                        self.gains[int(mid_str)] = tuple(float(v) for v in vals)
            sys.stdout.write(
                f"[i] Config: speed={self.max_speed} deg/s  "
                f"accel={self.max_accel} deg/s²  "
                f"blend={self.blend_window}s\r\n"
            )
        except Exception as e:
            sys.stdout.write(f"[!] Config error: {e}. Using defaults.\r\n")

    def load_csv(self, initial=False):
        try:
            new_waypoints = []
            with open(self.csv_file) as f:
                reader = csv.DictReader(f)
                for row in reader:
                    wp = {mid: float(row[str(mid)]) for mid in ALL_IDS}
                    wp['stop'] = float(row.get('stop', 0.0))
                    new_waypoints.append(wp)
            if not new_waypoints:
                raise ValueError("CSV is empty.")
            self.csv_waypoints = new_waypoints
            label = "Loaded" if initial else "Hot-reloaded"
            sys.stdout.write(f"[i] {label} {len(self.csv_waypoints)} waypoints.\r\n")
        except Exception as e:
            if initial:
                sys.stdout.write(f"[!] CSV error: {e}\r\n"); sys.exit(1)
            else:
                sys.stdout.write(f"[!] CSV reload failed: {e}. Keeping previous.\r\n")

    def open_socket(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((self.iface,))
        self.sock.setblocking(False)

    def flush_can_rx(self):
        if not self.sock: return
        while True:
            try:
                self.sock.recvfrom(16)
            except BlockingIOError:
                break

    def sock_send(self, can_id, data):
        frame = struct.pack("=IB3x8s", can_id, len(data), data.ljust(8, b'\x00'))
        for _ in range(5):
            try:
                self.sock.send(frame); return
            except BlockingIOError:
                time.sleep(0.0002)

    def sw_mit_send(self, mid, target_deg, vel_deg_s=0.0):
        self.current_targets[mid] = target_deg
        kp, kd, tff = self.gains[mid]
        p = float_to_uint(math.radians(target_deg), -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
        v = float_to_uint(math.radians(vel_deg_s),  -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12)
        k = float_to_uint(kp,  0.0, 500.0, 12)
        d = float_to_uint(kd,  0.0, 5.0,   12)
        t = float_to_uint(tff, -SW_T_MAX_NM, SW_T_MAX_NM, 12)
        self.sock_send(0x400 | 0x100 | mid, pack_mit_8bytes(p, v, k, d, t))

    def dm_mit_send(self, mid, target_deg, vel_deg_s=0.0):
        self.current_targets[mid] = target_deg
        kp, kd, tff = self.gains[mid]
        p = float_to_uint(math.radians(target_deg), -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
        v = float_to_uint(math.radians(vel_deg_s),  -DM_V_MAX_RPS, DM_V_MAX_RPS, 12)
        k = float_to_uint(kp,  0.0, 500.0, 12)
        d = float_to_uint(kd,  0.0, 5.0,   12)
        t = float_to_uint(tff, -DM_T_MAX_NM, DM_T_MAX_NM, 12)
        self.sock_send(mid, pack_mit_8bytes(p, v, k, d, t))

    def send_all(self, pos_dict, vel_dict=None):
        if vel_dict is None:
            vel_dict = {mid: 0.0 for mid in ALL_IDS}
        for mid in STEADYWIN_IDS:
            self.sw_mit_send(mid, pos_dict[mid], vel_dict[mid])
        for mid in DAMIAO_IDS:
            self.dm_mit_send(mid, pos_dict[mid], vel_dict[mid])

    def get_true_starting_position(self):
        sys.stdout.write("[i] Reading hardware positions...\r\n")
        positions = {}
        self.flush_can_rx()

        for mid in STEADYWIN_IDS:
            self.sock_send(0x400 | 0x100 | mid, pack_mit_8bytes(
                float_to_uint(0, -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16),
                float_to_uint(0, -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12),
                0, 0, float_to_uint(0, -SW_T_MAX_NM, SW_T_MAX_NM, 12)))
        for mid in DAMIAO_IDS:
            self.sock_send(mid, pack_mit_8bytes(
                float_to_uint(0, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16),
                float_to_uint(0, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12),
                0, 0, float_to_uint(0, -DM_T_MAX_NM, DM_T_MAX_NM, 12)))

        deadline = time.monotonic() + 1.0
        while len(positions) < len(ALL_IDS) and time.monotonic() < deadline:
            try:
                frame, _ = self.sock.recvfrom(16)
                can_id, dlc, data = struct.unpack("=IB3x8s", frame)
                can_id &= 0x1FFFFFFF
                pos_uint = (data[1] << 8) | data[2]
                if can_id in STEADYWIN_IDS:
                    positions[can_id] = math.degrees(
                        uint_to_float(pos_uint, -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16))
                elif can_id in DAMIAO_IDS:
                    positions[can_id] = math.degrees(
                        uint_to_float(pos_uint, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16))
            except BlockingIOError:
                pass

        for mid in ALL_IDS:
            if mid not in positions:
                sys.stdout.write(f"[!] Motor {mid} no reply — assuming 0.0°\r\n")
                positions[mid] = 0.0
        positions['stop'] = 0.0
        sys.stdout.write("[✓] Hardware positions read.\r\n")
        return positions

    def enable_all(self):
        sys.stdout.write("\r\n[!] STAND CLEAR — engaging in 5 seconds.\r\n")
        for i in range(5, 0, -1):
            sys.stdout.write(f"  {i}...\r\n"); time.sleep(1)

        sys.stdout.write("[1] Sending enable frames.\r\n")
        for mid in DAMIAO_IDS:
            self.sock_send(mid, bytes([0xFF]*7 + [0xFC]))
        sw_pos = int(round(SW_POS_MAX_RAD * 10))
        sw_vel = int(round(SW_VEL_MAX_RPS * 100))
        sw_tmx = int(round(SW_T_MAX_NM * 100))
        for mid in STEADYWIN_IDS:
            self.sock_send(0x100 | mid, struct.pack("<BHHH", 0xF0, sw_pos, sw_vel, sw_tmx))
        time.sleep(0.1)

        true_start = self.get_true_starting_position()

        sys.stdout.write(f"[2] Ramping stiffness over {ENABLE_RAMP_SECS}s.\r\n")
        steps = int(ENABLE_RAMP_SECS * STREAM_HZ)
        dt    = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        
        gc.disable()
        try:
            for step in range(steps + 1):
                next_tick += dt
                t     = step / steps
                scale = septic_s(t)           
                for mid in STEADYWIN_IDS:
                    kp, kd, tff = self.gains[mid]
                    p    = float_to_uint(math.radians(true_start[mid]), -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
                    v    = float_to_uint(0.0, -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12)
                    k    = float_to_uint(kp  * scale, 0.0, 500.0, 12)
                    d    = float_to_uint(kd  * scale, 0.0, 5.0,   12)
                    t_ff = float_to_uint(tff * scale, -SW_T_MAX_NM, SW_T_MAX_NM, 12)
                    self.sock_send(0x400 | 0x100 | mid, pack_mit_8bytes(p, v, k, d, t_ff))
                for mid in DAMIAO_IDS:
                    kp, kd, tff = self.gains[mid]
                    p    = float_to_uint(math.radians(true_start[mid]), -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
                    v    = float_to_uint(0.0, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12)
                    k    = float_to_uint(kp  * scale, 0.0, 500.0, 12)
                    d    = float_to_uint(kd  * scale, 0.0, 5.0,   12)
                    t_ff = float_to_uint(tff * scale, -DM_T_MAX_NM, DM_T_MAX_NM, 12)
                    self.sock_send(mid, pack_mit_8bytes(p, v, k, d, t_ff))
                
                self.flush_can_rx()
                
                if time.monotonic() > next_tick + 0.005:
                    next_tick = time.monotonic()
                precise_sleep(next_tick)
        finally:
            gc.enable()
            
        return true_start

    def disable_all(self):
        if not self.sock: return
        zero = pack_mit_8bytes(
            float_to_uint(0, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16),
            float_to_uint(0, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12),
            0, 0, float_to_uint(0, -DM_T_MAX_NM, DM_T_MAX_NM, 12))
        for mid in DAMIAO_IDS:
            self.sock_send(mid, zero)
        time.sleep(0.01)
        for mid in DAMIAO_IDS:
            self.sock_send(mid, bytes([0xFF]*7 + [0xFD]))
        for mid in STEADYWIN_IDS:
            self.sock_send(0x100 | mid, bytes([0xCF]))

    def _segment_duration(self, total_dist_deg):
        if total_dist_deg < 1e-6:
            return _MIN_SEGMENT_SECS
        T_vel   = (total_dist_deg * _SEPTIC_VEL_PEAK)   / self.max_speed
        T_accel = math.sqrt(total_dist_deg * _SEPTIC_ACCEL_PEAK / self.max_accel)
        return max(T_vel, T_accel, _MIN_SEGMENT_SECS)

    def precalculate_trajectory(self, waypoints_chunk):
        if len(waypoints_chunk) < 2:
            return []

        segment_dists = [
            max(abs(waypoints_chunk[i+1][mid] - waypoints_chunk[i][mid]) for mid in ALL_IDS)
            for i in range(len(waypoints_chunk) - 1)
        ]
        total_dist = sum(segment_dists)
        if total_dist == 0:
            return []

        duration = self._segment_duration(total_dist)
        steps    = max(2, int(duration * STREAM_HZ))

        U = [0.0]
        for d in segment_dists:
            U.append(U[-1] + d / total_dist)

        raw_frames = []
        for step in range(steps + 1):
            t     = step / steps
            s     = septic_s(t)
            ds_dt = septic_ds(t) / duration   

            seg = len(waypoints_chunk) - 2
            for i in range(len(U) - 1):
                if s <= U[i + 1]:
                    seg = i; break

            u0, u1   = U[seg], U[seg + 1]
            seg_span = u1 - u0
            f        = (s - u0) / seg_span if seg_span > 1e-9 else 1.0
            df_ds    = 1.0 / seg_span      if seg_span > 1e-9 else 0.0

            wp0, wp1 = waypoints_chunk[seg], waypoints_chunk[seg + 1]
            pos, vel = {}, {}
            for mid in ALL_IDS:
                delta    = wp1[mid] - wp0[mid]
                pos[mid] = wp0[mid] + delta * f
                vel[mid] = delta * df_ds * ds_dt
            raw_frames.append((pos, vel))

        sys.stdout.write(
            f"  Path: {len(waypoints_chunk)} wps  dist={total_dist:.1f}°  "
            f"T={duration:.2f}s  frames={len(raw_frames)}\r\n"
        )

        window = max(1, int(STREAM_HZ * self.blend_window))
        margin = max(1, int(len(raw_frames) * 0.10))
        smoothed = []
        for i, (pos_r, vel_r) in enumerate(raw_frames):
            if i < margin or i >= len(raw_frames) - margin:
                smoothed.append((pos_r, vel_r))
            else:
                lo = max(0, i - window // 2)
                hi = min(len(raw_frames), i + window // 2 + 1)
                n  = hi - lo
                sp = {mid: sum(raw_frames[j][0][mid] for j in range(lo, hi)) / n for mid in ALL_IDS}
                sv = {mid: sum(raw_frames[j][1][mid] for j in range(lo, hi)) / n for mid in ALL_IDS}
                smoothed.append((sp, sv))

        zero_vel = {mid: 0.0 for mid in ALL_IDS}
        smoothed[0]  = (raw_frames[0][0],  zero_vel)
        smoothed[-1] = (raw_frames[-1][0], zero_vel)
        return smoothed

    def _stream_frames(self, frames):
        dt        = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        
        gc.disable()
        try:
            for pos_dict, vel_dict in frames:
                next_tick += dt
                self.send_all(pos_dict, vel_dict)
                self.flush_can_rx()
                if time.monotonic() > next_tick + 0.005:
                    next_tick = time.monotonic()
                precise_sleep(next_tick)
        finally:
            gc.enable()

    def hold_position(self, target_wp, hold_secs):
        if hold_secs <= 0: return
        sys.stdout.write(f"  [HOLD] {hold_secs}s\r\n")
        zero_vel  = {mid: 0.0 for mid in ALL_IDS}
        steps     = int(hold_secs * STREAM_HZ)
        dt        = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        
        gc.disable()
        try:
            for _ in range(steps):
                next_tick += dt
                self.send_all(target_wp, zero_vel)
                self.flush_can_rx()
                if time.monotonic() > next_tick + 0.005:
                    next_tick = time.monotonic()
                precise_sleep(next_tick)
        finally:
            gc.enable()

    def _countdown(self, current_wp, fd):
        if CAPTURE_DELAY_SECS <= 0:
            return True   

        dt        = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        zero_vel  = {mid: 0.0 for mid in ALL_IDS}
        deadline  = time.monotonic() + CAPTURE_DELAY_SECS

        gc.disable()
        try:
            while time.monotonic() < deadline:
                next_tick += dt
                self.send_all(current_wp, zero_vel)
                self.flush_can_rx()

                remaining = deadline - time.monotonic()
                sys.stdout.write(
                    f"\r  [⏳] Starting in {remaining:.1f} s …  "
                    f"(press q to cancel)    "
                )
                sys.stdout.flush()

                r, _, _ = select.select([sys.stdin], [], [], 0)
                if r:
                    ch = sys.stdin.read(1).lower()
                    # Any interrupt key forces the E-Stop by raising KeyboardInterrupt
                    if ch in ('q', '\x1b', '\x03'):
                        sys.stdout.write("\r\n[!] Traverse interrupted!\r\n")
                        raise KeyboardInterrupt 

                if time.monotonic() > next_tick + 0.005:
                    next_tick = time.monotonic()
                precise_sleep(next_tick)
        finally:
            gc.enable()

        sys.stdout.write("\r" + " " * 60 + "\r")
        sys.stdout.flush()
        return True   

    def wait_for_start_signal(self, current_wp):
        sys.stdout.write(
            f"\r\n[*] Press [SPACE] to run  [q]/Ctrl+C to quit"
            f"  (delay after SPACE: {CAPTURE_DELAY_SECS:.1f} s)\r\n"
        )
        fd, old = sys.stdin.fileno(), termios.tcgetattr(sys.stdin.fileno())
        dt        = 1.0 / STREAM_HZ
        next_tick = time.monotonic()
        zero_vel  = {mid: 0.0 for mid in ALL_IDS}
        
        try:
            tty.setraw(fd)
            gc.disable()
            while True:
                next_tick += dt
                self.send_all(current_wp, zero_vel)
                self.flush_can_rx()
                
                r, _, _ = select.select([sys.stdin], [], [], 0)
                if r:
                    ch = sys.stdin.read(1).lower()
                    if ch == ' ':
                        break
                    # Force E-Stop
                    if ch in ('q', '\x1b', '\x03'):
                        raise KeyboardInterrupt
                        
                if time.monotonic() > next_tick + 0.005:
                    next_tick = time.monotonic()
                precise_sleep(next_tick)

            sys.stdout.write("\r\n[>] SPACE pressed.\r\n")
            proceed = self._countdown(current_wp, fd)

        finally:
            gc.enable()
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

        if proceed:
            sys.stdout.write("[>] STARTING\r\n")
        return proceed

    def play(self):
        self.open_socket()
        try:
            # ==========================================================
            # INNER TRY BLOCK: Handles standard operation and catches the 
            # 1st Ctrl+C to trigger the Emergency Brake.
            # ==========================================================
            try:
                true_start = self.enable_all()

                sys.stdout.write("[3] Moving to home (0°).\r\n")
                zero_wp = {mid: 0.0 for mid in ALL_IDS}
                zero_wp['stop'] = 0.0
                go_home = self.precalculate_trajectory([true_start, zero_wp])
                if go_home:
                    self._stream_frames(go_home)

                while True:
                    if not self.wait_for_start_signal(zero_wp):
                        continue   

                    self.load_config()
                    self.load_csv(initial=False)

                    execution_wps = [zero_wp] + self.csv_waypoints

                    sub_paths     = []
                    current_chunk = [execution_wps[0]]
                    for i in range(1, len(execution_wps)):
                        current_chunk.append(execution_wps[i])
                        if execution_wps[i].get('stop', 0.0) > 0.0 or i == len(execution_wps) - 1:
                            sub_paths.append((current_chunk, execution_wps[i].get('stop', 0.0)))
                            current_chunk = [execution_wps[i]]   

                    sys.stdout.write(f"[4] Executing {len(sub_paths)} segment(s).\r\n")
                    for idx, (chunk, stop_dur) in enumerate(sub_paths):
                        sys.stdout.write(f"  Segment {idx+1}/{len(sub_paths)}\r\n")
                        traj = self.precalculate_trajectory(chunk)
                        if traj:
                            self._stream_frames(traj)
                        if stop_dur > 0:
                            self.hold_position(chunk[-1], stop_dur)

                    sys.stdout.write("[✓] Complete.\r\n[5] Returning to home.\r\n")
                    ret = self.precalculate_trajectory([execution_wps[-1], zero_wp])
                    if ret:
                        self._stream_frames(ret)
                    sys.stdout.write("[✓] Home.\r\n")

            except KeyboardInterrupt:
                # ------------------------------------------------------------
                # STAGE 1: THE EMERGENCY BRAKE
                # ------------------------------------------------------------
                sys.stdout.write("\r\n\r\n=======================================================\r\n")
                sys.stdout.write("[!] EMERGENCY STOP TRIGGERED (1st Ctrl+C)\r\n")
                sys.stdout.write("[!] Arm is FROZEN perfectly in place. \r\n")
                sys.stdout.write("[!] Press Ctrl+C AGAIN to disable motors and drop arm.\r\n")
                sys.stdout.write("=======================================================\r\n")
                
                # Freeze at exact current targets with zero velocity
                zero_vel = {mid: 0.0 for mid in ALL_IDS}
                dt = 1.0 / STREAM_HZ
                next_tick = time.monotonic()
                
                gc.disable()
                try:
                    while True:
                        self.send_all(self.current_targets, zero_vel)
                        self.flush_can_rx()
                        
                        next_tick += dt
                        if time.monotonic() > next_tick + 0.005:
                            next_tick = time.monotonic()
                        precise_sleep(next_tick)
                finally:
                    gc.enable()

        except KeyboardInterrupt:
            # ------------------------------------------------------------
            # STAGE 2: THE SAFE DROP
            # ------------------------------------------------------------
            sys.stdout.write("\r\n\r\n[!] FINAL EXIT TRIGGERED (2nd Ctrl+C). Dropping arm.\r\n")
        finally:
            self.disable_all()
            if self.sock: self.sock.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Smooth waypoint player for 6-DOF arm.")
    p.add_argument("-i", "--iface", default="can0")
    p.add_argument("-f", "--file",  required=True, help="Waypoints CSV")
    p.add_argument("-s", "--speed", type=float, default=20.0, help="Max speed deg/s")
    p.add_argument("-d", "--delay", type=float, default=None,
                   help=f"Countdown delay after SPACE before traverse starts, "
                        f"in seconds (default: {CAPTURE_DELAY_SECS})")
    a = p.parse_args()
    if a.delay is not None:
        CAPTURE_DELAY_SECS = max(0.0, a.delay)
    ArmPlayer(iface=a.iface, csv_file=a.file, max_speed=a.speed).play()
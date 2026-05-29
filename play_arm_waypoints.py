#!/usr/bin/env python3
"""
RoboArm Smooth Trajectory Player (Quintic Smoother-Step Edition)

- Quintic Pathing (6t^5 - 15t^4 + 10t^3): Zero acceleration jumps, completely eliminating hardware jerk at high speeds.
- Dynamic Config: Auto-generates and reloads `config.json` on every [SPACE] press.
- Dynamic CSV: Re-reads `waypoints.csv` on every [SPACE] press for live trajectory editing.
- Hardware Sync: Prevents snapping by syncing to physical encoders on startup.
- Looping Playback: Waits for [SPACE] to execute. Holds position at Home and repeats.
"""

import socket
import struct
import time
import math
import csv
import sys
import argparse
import select
import termios
import tty
import json
import os

# ============================ CONFIG ========================================
STEADYWIN_IDS = [20, 21, 22]
DAMIAO_IDS    = [23, 24, 25]

STREAM_HZ = 100         # CAN broadcast rate (10ms)
ENABLE_RAMP_SECS = 3.0  # Time to slowly ramp Kp to avoid initial snapping

# Ranges matching motor firmware
SW_POS_MAX_RAD = 95.5
SW_VEL_MAX_RPS = 45.00
SW_T_MAX_NM    = 18.00

DM_P_MAX_RAD = 12.5
DM_V_MAX_RPS = 45.0
DM_T_MAX_NM  = 18.0
# ============================================================================

def float_to_uint(x, lo, hi, bits):
    x = max(lo, min(hi, x))
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))

def uint_to_float(x_int, p_min, p_max, bits):
    span = (1 << bits) - 1.0
    return ((x_int * (p_max - p_min)) / span) + p_min

def pack_mit_8bytes(p, v, kp, kd, tff):
    return bytes([
        (p  >> 8) & 0xFF,  p  & 0xFF,
        (v  >> 4) & 0xFF,  ((v  & 0xF) << 4) | ((kp >> 8) & 0xF),
        kp & 0xFF,
        (kd >> 4) & 0xFF,  ((kd & 0xF) << 4) | ((tff >> 8) & 0xF),
        tff & 0xFF,
    ])

def precise_sleep(next_tick):
    sleep_time = next_tick - time.time()
    if sleep_time > 0.002:
        time.sleep(sleep_time - 0.001)
    while time.time() < next_tick: 
        pass

class ArmPlayer:
    def __init__(self, iface, csv_file, max_speed):
        self.iface = iface
        self.csv_file = csv_file
        self.max_speed = max_speed
        self.blend_window = 0.3 
        
        self.csv_waypoints = []
        self.sock = None
        self.current_targets = {mid: 0.0 for mid in STEADYWIN_IDS + DAMIAO_IDS}
        
        self.gains = {
            20: (30.0,  1.5,  0.0),
            21: (120.0, 2.5,  0.0),
            22: (100.0, 2.0,  0.0),
            23: (20.0,  1.0,  0.0),
            24: (30.0,  1.0,  0.0),
            25: (15.0,  0.5,  0.0),
        }
        
        self.load_config() 
        self.load_csv(initial=True)

    def load_config(self):
        config_file = "config.json"
        
        default_config = {
            "max_speed_deg_s": self.max_speed,
            "blend_window_secs": self.blend_window,
            "gains": {str(k): list(v) for k, v in self.gains.items()}
        }
        
        if not os.path.exists(config_file):
            try:
                with open(config_file, "w") as f:
                    json.dump(default_config, f, indent=4)
                sys.stdout.write(f"[i] Created '{config_file}' for live PID/Speed tuning.\r\n")
            except Exception:
                pass
                
        try:
            with open(config_file, "r") as f:
                cfg = json.load(f)
                
            if "max_speed_deg_s" in cfg:
                self.max_speed = float(cfg["max_speed_deg_s"])
            if "blend_window_secs" in cfg:
                self.blend_window = float(cfg["blend_window_secs"])
            if "gains" in cfg:
                for mid_str, vals in cfg["gains"].items():
                    if len(vals) == 3:
                        self.gains[int(mid_str)] = tuple(float(v) for v in vals)
                        
            sys.stdout.write(f"[i] Hot-Reloaded config. Speed: {self.max_speed} deg/s\r\n")
        except Exception as e:
            sys.stdout.write(f"[!] Failed to parse '{config_file}': {e}. Using previous values in memory.\r\n")

    def load_csv(self, initial=False):
        try:
            new_waypoints = []
            with open(self.csv_file, 'r') as f:
                reader = csv.DictReader(f)
                for row in reader:
                    wp = {}
                    for mid in STEADYWIN_IDS + DAMIAO_IDS:
                        wp[mid] = float(row[str(mid)])
                    wp['stop'] = float(row.get('stop', 0.0))
                    new_waypoints.append(wp)
                    
            if not new_waypoints:
                raise ValueError("CSV is empty.")
                
            self.csv_waypoints = new_waypoints
            
            if initial:
                sys.stdout.write(f"Loaded {len(self.csv_waypoints)} CSV waypoints from {self.csv_file}\r\n")
            else:
                sys.stdout.write(f"[i] Hot-Reloaded {len(self.csv_waypoints)} waypoints from '{self.csv_file}'\r\n")
                
        except Exception as e:
            if initial:
                sys.stdout.write(f"Error loading CSV on startup: {e}\r\n")
                sys.exit(1)
            else:
                sys.stdout.write(f"[!] Failed to reload '{self.csv_file}': {e}. Using previous valid trajectory.\r\n")

    def open_socket(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((self.iface,))
        self.sock.setblocking(False)

    def sock_send(self, can_id, data):
        frame = struct.pack("=IB3x8s", can_id, len(data), data.ljust(8, b'\x00'))
        try:
            self.sock.send(frame)
        except BlockingIOError:
            pass 

    def sw_mit_send(self, mid, target_deg, target_vel_deg_s=0.0, kp_scale=1.0):
        self.current_targets[mid] = target_deg
        target_rad = math.radians(target_deg)
        target_rad_s = math.radians(target_vel_deg_s) 
        
        kp, kd, tff = self.gains[mid]
        kp *= kp_scale 
        
        p = float_to_uint(target_rad, -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
        v = float_to_uint(target_rad_s, -SW_VEL_MAX_RPS, SW_VEL_MAX_RPS, 12)
        k = float_to_uint(kp, 0.0, 500.0, 12)
        d = float_to_uint(kd, 0.0, 5.0, 12)
        t = float_to_uint(tff, -SW_T_MAX_NM, SW_T_MAX_NM, 12)
        
        self.sock_send(0x400 | 0x100 | mid, pack_mit_8bytes(p, v, k, d, t))

    def dm_mit_send(self, mid, target_deg, target_vel_deg_s=0.0, kp_scale=1.0):
        self.current_targets[mid] = target_deg
        target_rad = math.radians(target_deg)
        target_rad_s = math.radians(target_vel_deg_s) 
        
        kp, kd, tff = self.gains[mid]
        kp *= kp_scale 
        
        p = float_to_uint(target_rad, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
        v = float_to_uint(target_rad_s, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12)
        k = float_to_uint(kp, 0.0, 500.0, 12)
        d = float_to_uint(kd, 0.0, 5.0, 12)
        t = float_to_uint(tff, -DM_T_MAX_NM, DM_T_MAX_NM, 12)
        
        self.sock_send(mid, pack_mit_8bytes(p, v, k, d, t))

    def get_true_starting_position(self):
        sys.stdout.write("[i] Synchronizing with hardware to find true resting position...\r\n")
        positions = {}
        
        while True:
            try: self.sock.recvfrom(16)
            except BlockingIOError: break
            
        for mid in STEADYWIN_IDS: self.sw_mit_send(mid, 0, kp_scale=0)
        for mid in DAMIAO_IDS: self.dm_mit_send(mid, 0, kp_scale=0)
            
        timeout = time.time() + 1.0
        while len(positions) < 6 and time.time() < timeout:
            try:
                frame, _ = self.sock.recvfrom(16)
                can_id, dlc, data = struct.unpack("=IB3x8s", frame)
                can_id &= socket.CAN_EFF_MASK
                
                if can_id in STEADYWIN_IDS:
                    pos_uint = (data[1] << 8) | data[2]
                    positions[can_id] = math.degrees(uint_to_float(pos_uint, -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16))
                elif can_id in DAMIAO_IDS or can_id == 0:
                    mid = can_id
                    if can_id == 0:
                        motor_id_mod = data[0] & 0x0F
                        for dm_id in DAMIAO_IDS:
                            if dm_id % 16 == motor_id_mod: mid = dm_id; break
                    if mid in DAMIAO_IDS:
                        pos_uint = (data[1] << 8) | data[2]
                        positions[mid] = math.degrees(uint_to_float(pos_uint, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16))
            except BlockingIOError:
                pass
                
        for mid in STEADYWIN_IDS + DAMIAO_IDS:
            if mid not in positions:
                sys.stdout.write(f"[!] Warning: Motor {mid} didn't reply to sync. Assuming 0.0°\r\n")
                positions[mid] = 0.0
                
        positions['stop'] = 0.0 
        sys.stdout.write("[✓] Hardware synchronized.\r\n")
        return positions

    def wait_for_start_signal(self, current_wp):
        sys.stdout.write("\r\n[*] Arm is locked at the ZERO position.\r\n")
        sys.stdout.write("[*] Press [SPACE] to execute trajectory (or [q] / Ctrl+C to quit)...\r\n")
        
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        dt = 1.0 / STREAM_HZ
        next_tick = time.time()
        
        try:
            tty.setraw(fd)
            while True:
                next_tick += dt
                for mid in STEADYWIN_IDS:
                    self.sw_mit_send(mid, current_wp[mid], target_vel_deg_s=0.0)
                for mid in DAMIAO_IDS:
                    self.dm_mit_send(mid, current_wp[mid], target_vel_deg_s=0.0)
                    
                r, _, _ = select.select([sys.stdin], [], [], 0)
                if r:
                    ch = sys.stdin.read(1).lower()
                    if ch == ' ':
                        break 
                    elif ch in ('q', '\x1b', '\x03'):
                        raise KeyboardInterrupt 
                        
                precise_sleep(next_tick)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            
        sys.stdout.write("\r\n\r\n[>] STARTING...\r\n")

    def enable_all(self):
        sys.stdout.write("\r\n[!] WARNING: STAND CLEAR. Movement will begin shortly.\r\n")
        for i in range(5, 0, -1):
            sys.stdout.write(f"  Engaging hardware in {i} seconds...\r\n")
            time.sleep(1)
            
        sys.stdout.write("\r\n[1] ENABLING MOTORS\r\n")
        for mid in DAMIAO_IDS:
            self.sock_send(mid, bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]))
            
        sw_pos, sw_vel, sw_tmx = int(round(SW_POS_MAX_RAD * 10)), int(round(SW_VEL_MAX_RPS * 100)), int(round(SW_T_MAX_NM * 100))
        for mid in STEADYWIN_IDS:
            self.sock_send(0x100 | mid, struct.pack("<BHHH", 0xF0, sw_pos, sw_vel, sw_tmx))
        
        time.sleep(0.1)

        true_start_wp = self.get_true_starting_position()

        sys.stdout.write(f"[2] Ramping stiffness to lock resting posture over {ENABLE_RAMP_SECS} seconds...\r\n")
        steps = int(ENABLE_RAMP_SECS * STREAM_HZ)
        dt = 1.0 / STREAM_HZ
        next_tick = time.time()
        for step in range(steps + 1):
            next_tick += dt
            t = step / steps
            # Applied Quintic (Smoother-step) easing to the startup sequence to eliminate jolting
            kp_scale = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
            
            for mid in STEADYWIN_IDS: self.sw_mit_send(mid, true_start_wp[mid], kp_scale=kp_scale)
            for mid in DAMIAO_IDS: self.dm_mit_send(mid, true_start_wp[mid], kp_scale=kp_scale)
            precise_sleep(next_tick)
            
        return true_start_wp 

    def disable_all(self):
        sys.stdout.write("\r\n[!] EXIT TRIGGERED. DISABLING MOTORS IMMEDIATELY.\r\n")
        if not self.sock: return
            
        zero_mit = pack_mit_8bytes(float_to_uint(0, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16), float_to_uint(0, -DM_V_MAX_RPS, DM_V_MAX_RPS, 12), 0, 0, float_to_uint(0, -DM_T_MAX_NM, DM_T_MAX_NM, 12))
        for mid in DAMIAO_IDS: self.sock_send(mid, zero_mit)
        time.sleep(0.01)
        for mid in DAMIAO_IDS: self.sock_send(mid, bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]))
        for mid in STEADYWIN_IDS: self.sock_send(0x100 | mid, bytes([0xCF]))

    def hold_position(self, target_wp, hold_secs):
        if hold_secs <= 0: return
        sys.stdout.write(f"  [HOLD] Stop parameter triggered. Pausing for {hold_secs} seconds...\r\n")
        steps = int(hold_secs * STREAM_HZ)
        dt = 1.0 / STREAM_HZ
        next_tick = time.time()
        for _ in range(steps):
            next_tick += dt
            for mid in STEADYWIN_IDS:
                self.sw_mit_send(mid, target_wp[mid], target_vel_deg_s=0.0)
            for mid in DAMIAO_IDS:
                self.dm_mit_send(mid, target_wp[mid], target_vel_deg_s=0.0)
            precise_sleep(next_tick)

    def precalculate_trajectory(self, waypoints_chunk):
        if len(waypoints_chunk) < 2: return []

        total_dist = 0.0
        segment_dists = []
        for i in range(len(waypoints_chunk) - 1):
            max_diff = max(abs(waypoints_chunk[i+1][mid] - waypoints_chunk[i][mid]) for mid in STEADYWIN_IDS + DAMIAO_IDS)
            segment_dists.append(max_diff)
            total_dist += max_diff

        if total_dist == 0: return [] 

        U = [0.0]
        for d in segment_dists: U.append(U[-1] + d / total_dist)

        # Updated math: The Quintic curve peaks at 1.875x the average speed
        duration = (total_dist * 1.875) / self.max_speed
        if duration < 0.1: duration = 0.1
        steps = int(duration * STREAM_HZ)

        raw_frames = []
        for step in range(steps + 1):
            t = step / steps
            
            # --- QUINTIC (SMOOTHERSTEP) UPGRADE ---
            # s(t) = 6t^5 - 15t^4 + 10t^3
            s = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
            
            # Velocity Derivative ds/dt = 30t^4 - 60t^3 + 30t^2, factored as: 30 * t^2 * (1-t)^2
            ds_dt = (30.0 * (t ** 2) * ((1.0 - t) ** 2)) / duration
            # --------------------------------------
            
            seg_idx = 0
            for i in range(len(U) - 1):
                if U[i] <= s <= U[i+1]:
                    seg_idx = i
                    if s < U[i+1]: break
            if s >= 1.0: seg_idx = len(waypoints_chunk) - 2

            u_start, u_end = U[seg_idx], U[seg_idx + 1]
            seg_length = u_end - u_start
            
            f = (s - u_start) / seg_length if seg_length > 0 else 1.0
            df_ds = 1.0 / seg_length if seg_length > 0 else 0.0

            start_wp, end_wp = waypoints_chunk[seg_idx], waypoints_chunk[seg_idx + 1]

            frame_pos, frame_vel = {}, {}
            for mid in STEADYWIN_IDS + DAMIAO_IDS:
                delta_deg = end_wp[mid] - start_wp[mid]
                frame_pos[mid] = start_wp[mid] + delta_deg * f
                frame_vel[mid] = delta_deg * df_ds * ds_dt
            raw_frames.append((frame_pos, frame_vel))

        sys.stdout.write(f"  -> Path calculated. Segment duration: {duration:.2f}s\r\n")
        smoothed_frames = []
        window_size = max(1, int(STREAM_HZ * self.blend_window))

        for i in range(len(raw_frames)):
            start_idx = max(0, i - window_size // 2)
            end_idx = min(len(raw_frames), i + window_size // 2 + 1)
            count = end_idx - start_idx
            
            smooth_pos, smooth_vel = {}, {}
            for mid in STEADYWIN_IDS + DAMIAO_IDS:
                smooth_pos[mid] = sum(raw_frames[j][0][mid] for j in range(start_idx, end_idx)) / count
                smooth_vel[mid] = sum(raw_frames[j][1][mid] for j in range(start_idx, end_idx)) / count
            smoothed_frames.append((smooth_pos, smooth_vel))

        if smoothed_frames:
            smoothed_frames[0] = (raw_frames[0][0], {m: 0.0 for m in STEADYWIN_IDS + DAMIAO_IDS})
            smoothed_frames[-1] = (raw_frames[-1][0], {m: 0.0 for m in STEADYWIN_IDS + DAMIAO_IDS})

        return smoothed_frames

    def play(self):
        self.open_socket()
        try:
            true_start_wp = self.enable_all() 
            
            sys.stdout.write("\r\n[3] Erecting arm to Home/Zero position (0.0°)...\r\n")
            zero_wp = {mid: 0.0 for mid in STEADYWIN_IDS + DAMIAO_IDS}
            zero_wp['stop'] = 0.0 
            
            zero_setup_traj = self.precalculate_trajectory([true_start_wp, zero_wp])
            if zero_setup_traj:
                dt = 1.0 / STREAM_HZ
                next_tick = time.time()
                for pos_dict, vel_dict in zero_setup_traj:
                    next_tick += dt
                    for mid in STEADYWIN_IDS: self.sw_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                    for mid in DAMIAO_IDS: self.dm_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                    precise_sleep(next_tick)
            
            while True:
                self.wait_for_start_signal(zero_wp)
                
                self.load_config()
                self.load_csv(initial=False)
                
                execution_waypoints = [zero_wp] + self.csv_waypoints
                
                sys.stdout.write("\r\n[4] Calculating and Executing Trajectories...\r\n")
                
                sub_paths = []
                current_chunk = [execution_waypoints[0]]
                
                for i in range(1, len(execution_waypoints)):
                    current_chunk.append(execution_waypoints[i])
                    stop_time = execution_waypoints[i].get('stop', 0.0)
                    
                    if stop_time > 0.0 or i == len(execution_waypoints) - 1:
                        sub_paths.append((current_chunk, stop_time))
                        current_chunk = [execution_waypoints[i]] 
                        
                for chunk_idx, (chunk, stop_duration) in enumerate(sub_paths):
                    sys.stdout.write(f"\r\n--- Executing Path Segment {chunk_idx+1}/{len(sub_paths)} ---\r\n")
                    
                    trajectory = self.precalculate_trajectory(chunk)
                    if trajectory:
                        dt = 1.0 / STREAM_HZ
                        next_tick = time.time()
                        
                        for pos_dict, vel_dict in trajectory:
                            next_tick += dt
                            for mid in STEADYWIN_IDS: self.sw_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                            for mid in DAMIAO_IDS: self.dm_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                            precise_sleep(next_tick)
                    
                    if stop_duration > 0:
                        self.hold_position(chunk[-1], stop_duration)

                sys.stdout.write("\r\n[✓] Forward Trajectory Complete!\r\n")
                
                sys.stdout.write("\r\n[5] Generating final return path. Moving gracefully back to 0.0° (Zero)...\r\n")
                
                zero_chunk = [execution_waypoints[-1], zero_wp] 
                zero_traj = self.precalculate_trajectory(zero_chunk)
                
                if zero_traj:
                    dt = 1.0 / STREAM_HZ
                    next_tick = time.time()
                    for pos_dict, vel_dict in zero_traj:
                        next_tick += dt
                        for mid in STEADYWIN_IDS: self.sw_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                        for mid in DAMIAO_IDS: self.dm_mit_send(mid, pos_dict[mid], target_vel_deg_s=vel_dict[mid])
                        precise_sleep(next_tick)
                
                sys.stdout.write("\r\n[✓] Arm returned to Home.\r\n")
                
        except KeyboardInterrupt:
            sys.stdout.write("\r\n\r\n[!] Execution Interrupted by User (Ctrl+C).\r\n")
        finally:
            self.disable_all()
            if self.sock:
                self.sock.close()

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Smoothly play recorded waypoints.")
    parser.add_argument("-i", "--iface", type=str, default="can0", help="CAN interface")
    parser.add_argument("-f", "--file", type=str, required=True, help="Path to waypoints CSV file")
    parser.add_argument("-s", "--speed", type=float, default=25.0, help="Maximum speed in degrees per second (default: 25.0)")
    args = parser.parse_args()
    
    ArmPlayer(iface=args.iface, csv_file=args.file, max_speed=args.speed).play()
#!/usr/bin/env python3
"""
RoboArm Waypoint Recorder

Listens to the CAN bus for feedback frames from SteadyWin (IDs 20, 21, 22)
and DamiAo (IDs 23, 24, 25) motors. 

Controls:
  [SPACE] or [s] : Save current position of all 6 motors as a waypoint
  [p]            : Print the current live positions to the console
  [q] or [ESC]   : Quit and save all waypoints to a CSV file
"""

import socket
import struct
import select
import sys
import termios
import tty
import threading
import time
import math
import argparse
import csv

# ============================ CONFIG ========================================
STEADYWIN_IDS = [20, 21, 22]
DAMIAO_IDS    = [23, 24, 25]

SW_POS_MAX_RAD = 95.5
DM_P_MAX_RAD   = 12.5

CAN_FRAME_FMT = "=IB3x8s"
# ============================================================================

def uint_to_float(x_int, p_min, p_max, bits):
    span = (1 << bits) - 1.0
    return ((x_int * (p_max - p_min)) / span) + p_min

class WaypointRecorder:
    def __init__(self, iface="can0", output_file="waypoints.csv"):
        self.iface = iface
        self.output_file = output_file
        
        self.positions = {mid: 0.0 for mid in (STEADYWIN_IDS + DAMIAO_IDS)}
        self.waypoints = []
        self.running = True
        self.lock = threading.Lock()
        
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.bind((self.iface,))
        except OSError as e:
            print(f"Error binding to {self.iface}: {e}")
            sys.exit(1)
            
        self.sock.setblocking(False)

    def _can_listener(self):
        while self.running:
            ready = select.select([self.sock], [], [], 0.05)
            if ready[0]:
                try:
                    frame, _ = self.sock.recvfrom(16)
                    can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, frame)
                    can_id &= socket.CAN_EFF_MASK 
                    
                    if can_id in STEADYWIN_IDS:
                        pos_uint = (data[1] << 8) | data[2]
                        pos_rad = uint_to_float(pos_uint, -SW_POS_MAX_RAD, SW_POS_MAX_RAD, 16)
                        with self.lock:
                            self.positions[can_id] = math.degrees(pos_rad)
                            
                    elif can_id in DAMIAO_IDS or can_id == 0:
                        if can_id == 0:
                            motor_id_mod = data[0] & 0x0F
                            mid = None
                            for dm_id in DAMIAO_IDS:
                                if dm_id % 16 == motor_id_mod:
                                    mid = dm_id; break
                            if mid is None: continue
                        else:
                            mid = can_id

                        pos_uint = (data[1] << 8) | data[2]
                        pos_rad = uint_to_float(pos_uint, -DM_P_MAX_RAD, DM_P_MAX_RAD, 16)
                        with self.lock:
                            self.positions[mid] = math.degrees(pos_rad)

                except Exception:
                    pass

    def record_waypoint(self):
        with self.lock:
            snapshot = self.positions.copy()
            
        snapshot['timestamp'] = round(time.time(), 3)
        snapshot['stop'] = 0.0 # <--- Default stop added here
        self.waypoints.append(snapshot)
        
        sys.stdout.write(f"\r\n[+] Waypoint {len(self.waypoints)} recorded! (Default stop: 0.0s)\r\n")
        self.print_positions(snapshot)

    def print_positions(self, snap=None):
        if snap is None:
            with self.lock:
                snap = self.positions.copy()
                
        sys.stdout.write("    SteadyWin: ")
        for mid in STEADYWIN_IDS: sys.stdout.write(f"M{mid}: {snap[mid]:+7.2f}°  ")
        sys.stdout.write("\r\n    DamiAo:    ")
        for mid in DAMIAO_IDS: sys.stdout.write(f"M{mid}: {snap[mid]:+7.2f}°  ")
        sys.stdout.write("\r\n\r\n")

    def save_to_csv(self):
        if not self.waypoints:
            sys.stdout.write("\r\nNo waypoints recorded. Exiting.\r\n")
            return
            
        fields = ['timestamp', 'stop'] + STEADYWIN_IDS + DAMIAO_IDS
        try:
            with open(self.output_file, 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=fields)
                writer.writeheader()
                for wp in self.waypoints:
                    writer.writerow(wp)
            sys.stdout.write(f"\r\n[✓] Successfully saved {len(self.waypoints)} waypoints to '{self.output_file}'\r\n")
        except Exception as e:
            sys.stdout.write(f"\r\n[!] Failed to save waypoints: {e}\r\n")

    def run(self):
        sys.stdout.write(__doc__ + "\r\n")
        sys.stdout.write(f"Listening on {self.iface}...\r\n\r\n")
        
        threading.Thread(target=self._can_listener, daemon=True).start()

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        
        try:
            tty.setraw(fd)
            while self.running:
                r, _, _ = select.select([sys.stdin], [], [], 0.05)
                if r:
                    ch = sys.stdin.read(1).lower()
                    if ch in ('q', '\x1b', '\x03'):
                        self.running = False
                        break
                    elif ch in (' ', 's'):
                        self.record_waypoint()
                    elif ch == 'p':
                        sys.stdout.write("\r\n[i] Current Position:\r\n")
                        self.print_positions()
                        
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            self.running = False
            self.sock.close()
            self.save_to_csv()

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Record 6-DOF arm waypoints from CAN bus.")
    parser.add_argument("-i", "--iface", type=str, default="can0", help="CAN interface")
    parser.add_argument("-o", "--output", type=str, default="waypoints.csv", help="Output CSV file")
    args = parser.parse_args()
    WaypointRecorder(iface=args.iface, output_file=args.output).run()
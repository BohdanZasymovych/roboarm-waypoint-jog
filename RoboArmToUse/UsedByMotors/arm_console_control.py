#!/usr/bin/env python3

import sys
import time
import os
import builtins
import contextlib
from pathlib import Path

import can

PROJECT = str(Path(__file__).resolve().parent)
LEGACY = PROJECT + "/tools_legacy"
ZERO_CONFIG = PROJECT + "/robot_config/arm_zero_config_6motors.json"

sys.path.insert(0, LEGACY)
import arm_6motor_group_nonblocking_control as old


MOTORS = [20, 21, 22, 23, 24, 25]
STEADYWIN = [20, 21, 22]
DAMIAO = [23, 24, 25]

# Motors allowed for console control.
ENABLED_MOTORS = [21, 22, 23, 24, 25]

STEADYWIN_STEPS = 50
STEADYWIN_TICK_S = 0.008

DAMIAO_PLAN_SPEED = {
    20: 90.0,
    21: 90.0,
    22: 90.0,
    23: 70.0,
    24: 70.0,
    25: 70.0,
}

DAMIAO_PLAN_STEPS = {
    20: 5,
    21: 5,
    22: 5,
    23: 35,
    24: 35,
    25: 35,
}

LIMIT_DEG = {
    20: [-180.0, 180.0],
    21: [-180.0, 180.0],
    22: [-180.0, 180.0],
    23: [-120.0, 120.0],
    24: [-120.0, 120.0],
    25: [-120.0, 120.0],
}

# Safety gate for a single command.
# If requested movement is larger than this, command is rejected.
MAX_SAFE_DELTA_DEG = {
    20: 8.0,
    21: 8.0,
    22: 8.0,
    23: 15.0,
    24: 15.0,
    25: 15.0,
}


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap180(x):
    x = float(x)

    while x > 180.0:
        x -= 360.0

    while x < -180.0:
        x += 360.0

    return x


def smoothstep(x):
    x = clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def clamp_motor(mid, deg):
    deg = float(deg)

    if mid in STEADYWIN:
        deg = wrap180(deg)

    lo, hi = LIMIT_DEG[mid]
    return clamp(deg, lo, hi)


def raw_send(bus, arbitration_id, data, label):
    msg = can.Message(
        arbitration_id=int(arbitration_id),
        data=bytes(data),
        is_extended_id=False,
    )
    bus.send(msg)
    print(f"{label}: id=0x{arbitration_id:03X} data=" + " ".join(f"{b:02X}" for b in data))
    time.sleep(0.03)


class ArmConsoleControl:
    def __init__(self):
        old.CONFIG_PATH = ZERO_CONFIG
        old.MIN_STEPS = 5
        old.GLOBAL_TICK_S = 0.006
        old.HOLD_TIME_S = 0.0

        print("Opening CAN...")
        self.bus = old.open_bus()
        self.config = old.load_config()

        self.software_state = {
            "damiao_user_deg": {
                23: 0.0,
                24: 0.0,
                25: 0.0,
            }
        }

        self.current_deg = {m: 0.0 for m in MOTORS}

        print("Setting Damiao POSVEL mode...")
        old.setup_all_damiao(self.bus)

        self.read_positions()

        print()
        print("ARM CONSOLE CONTROL")
        print("Commands:")
        print("  <motor> <deg>       relative move, example: 22 -3")
        print("  abs <motor> <deg>   absolute target, example: abs 21 30")
        print("  p                   print software pose")
        print("  read                read current positions again")
        print("  e                   enable all motors")
        print("  d                   disable/free all motors")
        print("  q                   quit")
        print()

    def read_positions(self):
        print()
        print("Reading current positions...")

        for mid in MOTORS:
            try:
                deg = float(
                    old.get_current_user_deg(
                        self.bus,
                        self.config,
                        mid,
                        self.software_state,
                    )
                )

                deg = clamp_motor(mid, deg)
                self.current_deg[mid] = deg

                if mid in DAMIAO:
                    self.software_state["damiao_user_deg"][mid] = deg

                print(f"  M{mid}: {deg:+.3f} deg")

            except Exception as exc:
                print(f"  WARN M{mid}: cannot read, keep software value {self.current_deg[mid]:+.3f}: {exc}")

        print()

    def steadywin_user_deg_to_counts(self, mid, user_deg):
        internal_deg = old.to_internal_deg(mid, user_deg)
        zero_counts = self.config["steadywin"][str(mid)]["zero_counts"]
        return zero_counts + old.deg_to_counts(internal_deg)

    def move_steadywin_to(self, mid, target):
        current = self.current_deg[mid]
        target = clamp_motor(mid, target)

        print(f"M{mid} SteadyWin: {current:+.3f} -> {target:+.3f} deg")

        last_counts = None

        for i in range(STEADYWIN_STEPS + 1):
            s = smoothstep(i / STEADYWIN_STEPS)
            cmd_deg = current + (target - current) * s
            counts = self.steadywin_user_deg_to_counts(mid, cmd_deg)

            if counts != last_counts or i == STEADYWIN_STEPS:
                old.steadywin_send_counts(self.bus, mid, counts)
                last_counts = counts

            try:
                old.drain(self.bus, 0.0005)
            except Exception:
                pass

            time.sleep(STEADYWIN_TICK_S)

        self.current_deg[mid] = target

    def move_damiao_to(self, mid, target):
        current = self.current_deg[mid]
        target = clamp_motor(mid, target)

        print(f"M{mid} Damiao: {current:+.3f} -> {target:+.3f} deg")

        old_input = builtins.input
        old_get_current = old.get_current_user_deg

        def cached_get_current_user_deg(bus_arg, config_arg, motor_id, software_state_arg):
            return float(self.current_deg.get(motor_id, 0.0))

        try:
            builtins.input = lambda prompt="": "MOVE"
            old.get_current_user_deg = cached_get_current_user_deg

            targets = {mid: target}

            with open(os.devnull, "w") as devnull:
                with contextlib.redirect_stdout(devnull):
                    plan = old.build_multi_plan(
                        self.bus,
                        self.config,
                        targets,
                        self.software_state,
                    )

                    old.execute_multi_plan(
                        self.bus,
                        plan,
                        DAMIAO_PLAN_SPEED,
                        DAMIAO_PLAN_STEPS,
                        self.software_state,
                    )

            self.current_deg[mid] = target
            self.software_state["damiao_user_deg"][mid] = target

        finally:
            old.get_current_user_deg = old_get_current
            builtins.input = old_input

    def move_to(self, mid, target):
        if mid not in MOTORS:
            print(f"ERROR: unsupported motor {mid}. Use 20..25.")
            return

        if mid not in ENABLED_MOTORS:
            print(f"ERROR: M{mid} is disabled for safety. Testing only M21, M22, M23, M24, M25.")
            return

        if mid not in ENABLED_MOTORS:
            print(f"ERROR: M{mid} is disabled for safety.")
            return

        current = float(self.current_deg[mid])
        target = float(target)

        # Do not wrap requested target here. Wrapping near +-180 can create a huge jump.
        lo, hi = LIMIT_DEG[mid]
        target = clamp(target, lo, hi)

        delta = target - current

        if abs(delta) > MAX_SAFE_DELTA_DEG[mid]:
            print(
                f"REJECT M{mid}: unsafe jump current={current:+.3f} "
                f"target={target:+.3f} delta={delta:+.3f}. "
                f"Limit={MAX_SAFE_DELTA_DEG[mid]:.1f} deg"
            )
            return

        if mid in STEADYWIN:
            self.move_steadywin_to(mid, target)
        else:
            self.move_damiao_to(mid, target)

        print(f"Done M{mid}: {self.current_deg[mid]:+.3f} deg")

    def move_relative(self, mid, delta):
        self.move_to(mid, self.current_deg[mid] + float(delta))

    def enable_steadywin(self):
        for mid in STEADYWIN:
            raw_send(self.bus, mid, [0x88], f"SteadyWin M{mid} ENABLE 88")

    def disable_steadywin(self):
        for mid in STEADYWIN:
            raw_send(self.bus, mid, [0x80], f"SteadyWin M{mid} DISABLE 80")

    def enable_damiao(self):
        for mid in DAMIAO:
            raw_send(
                self.bus,
                mid,
                [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC],
                f"Damiao M{mid} ENABLE FC",
            )

        try:
            old.setup_all_damiao(self.bus)
        except Exception as exc:
            print(f"WARN setup_all_damiao failed: {exc}")

    def disable_damiao(self):
        for mid in DAMIAO:
            raw_send(
                self.bus,
                mid,
                [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD],
                f"Damiao M{mid} DISABLE FD",
            )

    def enable_all(self):
        print("ENABLE ALL")
        self.enable_steadywin()
        self.enable_damiao()

    def disable_all(self):
        print("DISABLE ALL")
        self.disable_steadywin()
        self.disable_damiao()

    def print_pose(self):
        print("software pose:")
        for mid in MOTORS:
            print(f"  M{mid}: {self.current_deg[mid]:+.3f} deg")

    def loop(self):
        while True:
            raw = input("arm-console> ").strip().lower()

            if raw in ("q", "quit", "exit"):
                break

            if raw == "":
                continue

            if raw == "p":
                self.print_pose()
                continue

            if raw == "read":
                self.read_positions()
                continue

            if raw == "e":
                self.enable_all()
                continue

            if raw == "d":
                self.disable_all()
                continue

            parts = raw.split()

            try:
                if len(parts) == 2:
                    mid = int(parts[0])
                    deg = float(parts[1])
                    self.move_relative(mid, deg)
                    continue

                if len(parts) == 3 and parts[0] == "abs":
                    mid = int(parts[1])
                    deg = float(parts[2])
                    self.move_to(mid, deg)
                    continue

            except ValueError:
                pass

            print("Bad command. Use: 22 -3 | abs 22 30 | p | read | e | d | q")

    def close(self):
        try:
            self.bus.shutdown()
        except Exception:
            pass

        print("CAN closed")


def main():
    app = None

    try:
        app = ArmConsoleControl()
        app.loop()

    except KeyboardInterrupt:
        pass

    finally:
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()

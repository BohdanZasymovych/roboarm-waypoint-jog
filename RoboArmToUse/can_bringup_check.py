#!/usr/bin/env python3

import sys
import time
from pathlib import Path

PROJECT = str(Path(__file__).resolve().parent)
LEGACY = PROJECT + "/tools_legacy"
ZERO_CONFIG = PROJECT + "/robot_config/arm_zero_config_6motors.json"

sys.path.insert(0, LEGACY)
import arm_6motor_group_nonblocking_control as old


STEADYWIN = [20, 21, 22]
DAMIAO = [23, 24, 25]


def passive_listen(bus, duration_s=2.0):
    print()
    print(f"PASSIVE LISTEN {duration_s:.1f}s")
    print("No motion commands are sent.")

    end_t = time.time() + duration_s
    seen = {}

    while time.time() < end_t:
        msg = bus.recv(timeout=0.05)
        if msg is None:
            continue

        seen[msg.arbitration_id] = seen.get(msg.arbitration_id, 0) + 1

    if not seen:
        print("RX: none")
    else:
        print("RX IDs:")
        for can_id, count in sorted(seen.items()):
            print(f"  0x{can_id:03X}: {count}")


def check_steadywin(bus):
    print()
    print("STEADYWIN CHECK")
    print("Reading status/position only. No motion.")

    alive = []

    for mid in STEADYWIN:
        try:
            deg = old.read_steadywin_position(bus, mid)
            print(f"  M{mid}: OK position={deg:+.3f} deg")
            alive.append(mid)
        except Exception as exc:
            print(f"  M{mid}: FAIL {exc}")

    return alive


def check_damiao(bus):
    print()
    print("DAMIAO CHECK")
    print("Reading registers only. No motion.")

    alive = []

    for mid in DAMIAO:
        try:
            reg7 = old.damiao_read_reg(bus, mid, 7)
            reg8 = old.damiao_read_reg(bus, mid, 8)
            reg10 = old.damiao_read_reg(bus, mid, 10)

            print(f"  M{mid}: OK reg7={reg7} reg8={reg8} reg10={reg10}")
            alive.append(mid)
        except Exception as exc:
            print(f"  M{mid}: FAIL {exc}")

    return alive


def main():
    old.CONFIG_PATH = ZERO_CONFIG

    print("CAN BRINGUP CHECK")
    print(f"PROJECT     = {PROJECT}")
    print(f"LEGACY      = {LEGACY}")
    print(f"ZERO_CONFIG = {ZERO_CONFIG}")
    print()

    print("Opening CAN...")
    bus = old.open_bus()
    print("CAN opened successfully")

    try:
        passive_listen(bus, 2.0)

        sw_alive = check_steadywin(bus)
        dm_alive = check_damiao(bus)

        print()
        print("SUMMARY")
        print(f"  SteadyWin alive: {sw_alive}")
        print(f"  Damiao alive   : {dm_alive}")
        print(f"  Total alive    : {len(sw_alive) + len(dm_alive)} / 6")

        if len(sw_alive) + len(dm_alive) == 6:
            print("RESULT: OK, all 6 motors visible.")
        else:
            print("RESULT: PARTIAL, not all motors visible.")

    finally:
        try:
            bus.shutdown()
        except Exception:
            pass
        print("CAN closed")


if __name__ == "__main__":
    main()

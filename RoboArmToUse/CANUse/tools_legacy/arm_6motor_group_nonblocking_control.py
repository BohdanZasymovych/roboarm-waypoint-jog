import json
import math
import struct
import time
from pathlib import Path

import usb.core
import can


VID = 0x1D50
PID = 0x606F
BITRATE = 1_000_000

CONFIG_PATH = "arm_zero_config_6motors.json"

STEADYWIN_IDS = [20, 21, 22]
DAMIAO_IDS = [23, 24, 25]
ALL_MOTOR_IDS = [20, 21, 22, 23, 24, 25]

COUNTS_PER_REV = 16384.0

DEFAULT_SPEED_DEG_S = {
    20: 100.0,
    21: 100.0,
    22: 100.0,
    23: 100.0,
    24: 100.0,
    25: 100.0,
}

DEFAULT_STEPS = {
    20: 300,
    21: 300,
    22: 300,
    23: 300,
    24: 300,
    25: 300,
}

DIRECTION_SIGN = {
    20: 1,
    21: 1,
    22: 1,
    23: 1,
    24: 1,
    25: 1,
}

MAX_ABS_TARGET_DEG = 180.0

GLOBAL_TICK_S = 0.015
HOLD_TIME_S = 0.6

MIN_STEPS = 20
MAX_STEPS = 5000


def hb(data):
    return " ".join(f"{b:02X}" for b in data)


def deg_to_counts(deg: float) -> int:
    return int(round(deg * COUNTS_PER_REV / 360.0))


def counts_to_deg(counts: int) -> float:
    return counts * 360.0 / COUNTS_PER_REV


def deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def smoothstep(x: float) -> float:
    x = clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def open_bus():
    dev = usb.core.find(idVendor=VID, idProduct=PID)

    if dev is None:
        raise RuntimeError("CANable2 not found")

    print(f"USB OK: bus={dev.bus}, address={dev.address}, product={dev.product}")

    bus = can.Bus(
        interface="gs_usb",
        channel=dev.product,
        bus=dev.bus,
        address=dev.address,
        bitrate=BITRATE,
    )

    print(f"CAN OK: bitrate={BITRATE}")
    return bus


def tx(bus, arb_id, data, verbose=False):
    msg = can.Message(
        arbitration_id=arb_id,
        data=data,
        is_extended_id=False,
    )
    bus.send(msg)

    if verbose:
        print(f"TX id=0x{arb_id:03X} data={hb(data)}")


def drain(bus, seconds=0.003):
    deadline = time.time() + seconds

    while time.time() < deadline:
        bus.recv(timeout=0.001)


def load_config():
    path = Path(CONFIG_PATH)

    if not path.exists():
        raise RuntimeError(f"Missing {CONFIG_PATH}")

    return json.loads(path.read_text(encoding="utf-8"))


def to_internal_deg(motor_id, user_deg):
    return user_deg * DIRECTION_SIGN[motor_id]


def to_user_deg(motor_id, internal_deg):
    return internal_deg * DIRECTION_SIGN[motor_id]


def read_steadywin_position(bus, motor_id):
    drain(bus, 0.03)

    tx(bus, motor_id, [0xAE])
    time.sleep(0.02)
    tx(bus, 0x100 | motor_id, [0xA3])

    deadline = time.time() + 0.6

    status = None
    position = None

    while time.time() < deadline:
        msg = bus.recv(timeout=0.04)

        if msg is None or not msg.is_rx:
            continue

        if msg.arbitration_id != motor_id:
            continue

        data = list(msg.data)

        if len(data) >= 8 and data[0] == 0xAE:
            status = {
                "voltage": (data[1] | (data[2] << 8)) * 0.01,
                "current": (data[3] | (data[4] << 8)) * 0.01,
                "temp": data[5],
                "mode": data[6],
                "fault": data[7],
            }

        if len(data) >= 7 and data[0] in (0xA3, 0xC2, 0xC3):
            single = data[1] | (data[2] << 8)
            multi = struct.unpack("<i", bytes(data[3:7]))[0]

            position = {
                "cmd": data[0],
                "single": single,
                "multi": multi,
                "deg_raw": counts_to_deg(multi),
            }

    return status, position


def steadywin_send_counts(bus, motor_id, counts):
    data = [0xC2] + list(struct.pack("<i", int(counts)))
    tx(bus, motor_id, data)


def parse_damiao_register(msg):
    if msg is None or not msg.is_rx:
        return None

    data = list(msg.data)

    if len(data) != 8:
        return None

    mid = data[0] | (data[1] << 8)
    op = data[2]
    reg = data[3]
    value = data[4] | (data[5] << 8) | (data[6] << 16) | (data[7] << 24)

    if op not in (0x33, 0x55):
        return None

    return {
        "mid": mid,
        "op": op,
        "reg": reg,
        "value": value,
    }


def damiao_read_reg(bus, motor_id, reg):
    drain(bus, 0.03)

    data = [
        motor_id & 0xFF,
        (motor_id >> 8) & 0xFF,
        0x33,
        reg & 0xFF,
        0x00,
        0x00,
        0x00,
        0x00,
    ]

    tx(bus, 0x7FF, data)

    deadline = time.time() + 0.45

    while time.time() < deadline:
        msg = bus.recv(timeout=0.04)
        parsed = parse_damiao_register(msg)

        if parsed is None:
            continue

        if parsed["mid"] == motor_id and parsed["reg"] == reg:
            return parsed["value"]

    return None


def damiao_write_reg(bus, motor_id, reg, value):
    drain(bus, 0.03)

    data = [
        motor_id & 0xFF,
        (motor_id >> 8) & 0xFF,
        0x55,
        reg & 0xFF,
        value & 0xFF,
        (value >> 8) & 0xFF,
        (value >> 16) & 0xFF,
        (value >> 24) & 0xFF,
    ]

    tx(bus, 0x7FF, data)

    deadline = time.time() + 0.45

    while time.time() < deadline:
        msg = bus.recv(timeout=0.04)
        parsed = parse_damiao_register(msg)

        if parsed is None:
            continue

        if parsed["mid"] == motor_id and parsed["reg"] == reg:
            return parsed["value"]

    return None


def damiao_disable(bus, motor_id):
    tx(
        bus,
        motor_id,
        [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD],
    )
    drain(bus, 0.12)


def damiao_enable(bus, motor_id):
    tx(
        bus,
        motor_id,
        [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC],
    )
    drain(bus, 0.12)


def damiao_send_posvel(bus, motor_id, target_rad, speed_rad_s):
    data = list(struct.pack("<ff", float(target_rad), float(speed_rad_s)))
    tx(bus, 0x100 + motor_id, data)


def setup_damiao_posvel(bus, motor_id):
    mode = damiao_read_reg(bus, motor_id, 10)

    print(f"DM {motor_id}: reg10 before = {mode}")

    if mode != 2:
        damiao_disable(bus, motor_id)
        wr = damiao_write_reg(bus, motor_id, 10, 2)
        print(f"DM {motor_id}: write reg10=2 -> {wr}")

    mode_after = damiao_read_reg(bus, motor_id, 10)
    print(f"DM {motor_id}: reg10 after = {mode_after}")

    damiao_enable(bus, motor_id)


def setup_all_damiao(bus):
    print()
    print("SETUP DAMIAO POSVEL MODE")

    for motor_id in DAMIAO_IDS:
        setup_damiao_posvel(bus, motor_id)


def get_current_user_deg(bus, config, motor_id, software_state):
    if motor_id in STEADYWIN_IDS:
        _, pos = read_steadywin_position(bus, motor_id)

        if pos is None:
            raise RuntimeError(f"Cannot read SteadyWin {motor_id}")

        zero_counts = config["steadywin"][str(motor_id)]["zero_counts"]
        internal_deg = counts_to_deg(pos["multi"] - zero_counts)

        return to_user_deg(motor_id, internal_deg)

    if motor_id in DAMIAO_IDS:
        return software_state["damiao_user_deg"].get(motor_id, 0.0)

    raise RuntimeError(f"Unknown motor {motor_id}")


def build_multi_plan(bus, config, targets_user_deg, software_state):
    plan = {}

    for motor_id, target_user_deg in targets_user_deg.items():
        if abs(target_user_deg) > MAX_ABS_TARGET_DEG:
            raise RuntimeError(
                f"M{motor_id}: target {target_user_deg} exceeds ±{MAX_ABS_TARGET_DEG} deg"
            )

        internal_target_deg = to_internal_deg(motor_id, target_user_deg)

        if motor_id in STEADYWIN_IDS:
            _, pos = read_steadywin_position(bus, motor_id)

            if pos is None:
                raise RuntimeError(f"Cannot read SteadyWin {motor_id}")

            zero_counts = config["steadywin"][str(motor_id)]["zero_counts"]

            start_counts = pos["multi"]
            target_counts = zero_counts + deg_to_counts(internal_target_deg)

            internal_start_deg = counts_to_deg(start_counts - zero_counts)
            user_start_deg = to_user_deg(motor_id, internal_start_deg)

            plan[motor_id] = {
                "type": "steadywin",
                "user_start_deg": user_start_deg,
                "user_target_deg": target_user_deg,
                "internal_start_deg": internal_start_deg,
                "internal_target_deg": internal_target_deg,
                "start_counts": start_counts,
                "target_counts": target_counts,
                "last_counts": None,
            }

        elif motor_id in DAMIAO_IDS:
            user_start_deg = software_state["damiao_user_deg"].get(motor_id, 0.0)
            internal_start_deg = to_internal_deg(motor_id, user_start_deg)

            plan[motor_id] = {
                "type": "damiao",
                "user_start_deg": user_start_deg,
                "user_target_deg": target_user_deg,
                "internal_start_deg": internal_start_deg,
                "internal_target_deg": internal_target_deg,
                "start_rad": deg_to_rad(internal_start_deg),
                "target_rad": deg_to_rad(internal_target_deg),
                "last_rad": None,
            }

        else:
            raise RuntimeError(f"Unknown motor {motor_id}")

    return plan


def execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state):
    if not plan:
        print("No motors selected.")
        return

    max_time = 0.0

    for motor_id, state in plan.items():
        delta = abs(state["user_target_deg"] - state["user_start_deg"])
        speed = max(1.0, abs(speed_by_id[motor_id]))
        motor_time = delta / speed
        max_time = max(max_time, motor_time)

    max_steps = max(steps_by_id[motor_id] for motor_id in plan)
    max_steps = int(clamp(max_steps, 1, 10000))

    total_steps = max(MIN_STEPS, max_steps)

    if max_time < 0.02:
        print("Already near target.")
        return

    tick_s = max_time / total_steps
    tick_s = clamp(tick_s, GLOBAL_TICK_S, 0.06)

    total_time = total_steps * tick_s

    print()
    print("MULTI-MOTOR NON-BLOCKING MOVE")
    print(f"  motors     = {sorted(plan.keys())}")
    print(f"  total_time = {total_time:.3f}s")
    print(f"  steps      = {total_steps}")
    print(f"  tick       = {tick_s:.4f}s")
    print("  convention = clockwise minus, counter-clockwise plus")
    print()

    for motor_id, state in sorted(plan.items()):
        print(
            f"  M{motor_id}: "
            f"{state['user_start_deg']:+.3f} -> {state['user_target_deg']:+.3f} deg, "
            f"speed={speed_by_id[motor_id]:.1f}, "
            f"steps={steps_by_id[motor_id]}, "
            f"dir={DIRECTION_SIGN[motor_id]}"
        )

    print()
    confirm = input("Type MOVE: ").strip()

    if confirm != "MOVE":
        print("Cancelled")
        return

    t0 = time.time()
    next_tick = t0
    last_print = 0.0

    for step_index in range(total_steps + 1):
        now = time.time()
        elapsed = now - t0

        for motor_id, state in plan.items():
            start = state["user_start_deg"]
            target = state["user_target_deg"]
            distance = abs(target - start)
            speed = max(1.0, abs(speed_by_id[motor_id]))

            if distance < 1e-6:
                motor_progress = 1.0
            else:
                motor_time = distance / speed
                if motor_time < 0.02:
                    motor_progress = 1.0
                else:
                    motor_progress = clamp(elapsed / motor_time, 0.0, 1.0)

            s = smoothstep(motor_progress)

            user_cmd_deg = start + (target - start) * s
            internal_cmd_deg = to_internal_deg(motor_id, user_cmd_deg)

            if state["type"] == "steadywin":
                zero_counts = None

                # zero_counts is already embedded through target_counts/start_counts,
                # so interpolate counts directly for consistency.
                cmd_counts_float = state["start_counts"] + (
                    state["target_counts"] - state["start_counts"]
                ) * s

                cmd_counts = int(round(cmd_counts_float))

                if state["last_counts"] != cmd_counts or step_index == total_steps:
                    steadywin_send_counts(bus, motor_id, cmd_counts)
                    state["last_counts"] = cmd_counts

            elif state["type"] == "damiao":
                cmd_rad = deg_to_rad(internal_cmd_deg)
                speed_rad_s = deg_to_rad(max(1.0, abs(speed_by_id[motor_id])))

                damiao_send_posvel(bus, motor_id, cmd_rad, speed_rad_s)
                state["last_rad"] = cmd_rad

        drain(bus, 0.002)

        now = time.time()

        if now - last_print >= 0.35 or step_index == total_steps:
            parts = []

            for motor_id, state in sorted(plan.items()):
                start = state["user_start_deg"]
                target = state["user_target_deg"]
                distance = abs(target - start)
                speed = max(1.0, abs(speed_by_id[motor_id]))

                if distance < 1e-6:
                    motor_progress = 1.0
                else:
                    motor_time = distance / speed
                    motor_progress = clamp((now - t0) / max(0.02, motor_time), 0.0, 1.0)

                s = smoothstep(motor_progress)
                user_cmd = start + (target - start) * s

                parts.append(f"M{motor_id}:{user_cmd:+7.2f}")

            print(f"t={now - t0:6.2f}s  " + " | ".join(parts))
            last_print = now

        next_tick += tick_s
        sleep_time = next_tick - time.time()

        if sleep_time > 0:
            time.sleep(sleep_time)

    hold_start = time.time()

    while time.time() - hold_start < HOLD_TIME_S:
        for motor_id, state in plan.items():
            if state["type"] == "steadywin":
                steadywin_send_counts(bus, motor_id, state["target_counts"])

            elif state["type"] == "damiao":
                speed_rad_s = deg_to_rad(max(1.0, abs(speed_by_id[motor_id])))
                damiao_send_posvel(bus, motor_id, state["target_rad"], speed_rad_s)

        drain(bus, 0.003)
        time.sleep(0.04)

    for motor_id, state in plan.items():
        if state["type"] == "damiao":
            software_state["damiao_user_deg"][motor_id] = state["user_target_deg"]

    print("DONE")


def status_all(bus, config, software_state, speed_by_id, steps_by_id):
    print()
    print("STATUS ALL")
    print("Convention: clockwise = minus, counter-clockwise = plus")

    for motor_id in STEADYWIN_IDS:
        status, pos = read_steadywin_position(bus, motor_id)

        print(f"SW {motor_id}:")

        if pos is None:
            print("  position = NO DATA")
        else:
            zero_counts = config["steadywin"][str(motor_id)]["zero_counts"]
            internal_deg = counts_to_deg(pos["multi"] - zero_counts)
            user_deg = to_user_deg(motor_id, internal_deg)

            print(
                f"  raw={pos['multi']} "
                f"zero={zero_counts} "
                f"user_angle={user_deg:+.3f} deg "
                f"dir={DIRECTION_SIGN[motor_id]}"
            )

        if status is not None:
            print(
                f"  U={status['voltage']:.2f}V "
                f"I={status['current']:.2f}A "
                f"T={status['temp']}C "
                f"mode={status['mode']} "
                f"fault=0x{status['fault']:02X}"
            )

        print(f"  speed={speed_by_id[motor_id]:.2f} deg/s steps={steps_by_id[motor_id]}")

    for motor_id in DAMIAO_IDS:
        r7 = damiao_read_reg(bus, motor_id, 7)
        r8 = damiao_read_reg(bus, motor_id, 8)
        r10 = damiao_read_reg(bus, motor_id, 10)
        user_deg = software_state["damiao_user_deg"].get(motor_id, 0.0)

        print(f"DM {motor_id}:")
        print(
            f"  reg7={r7} reg8={r8} reg10={r10} "
            f"user_angle={user_deg:+.3f} deg "
            f"dir={DIRECTION_SIGN[motor_id]}"
        )
        print(f"  speed={speed_by_id[motor_id]:.2f} deg/s steps={steps_by_id[motor_id]}")


def print_help():
    print()
    print("Commands:")
    print("  status")
    print("      Read all states.")
    print()
    print("  setup_dm")
    print("      Set Damiao 23/24/25 to position-velocity mode.")
    print()
    print("  select <ids...>")
    print("      Select motors for group move. Example: select 20 21 24")
    print()
    print("  select all")
    print("      Select all 6 motors.")
    print()
    print("  speed <id> <deg_s>")
    print("  speed all <deg_s>")
    print("      Set motor speed.")
    print()
    print("  steps <id> <n>")
    print("  steps all <n>")
    print("      Set step/profile resolution.")
    print()
    print("  dir <id> <1|-1>")
    print("      Invert physical direction if needed.")
    print()
    print("  move <deg>")
    print("      Selected motors go to same absolute angle.")
    print()
    print("  movev <id:deg> <id:deg> ...")
    print("      Selected arbitrary targets at the same time.")
    print("      Example: movev 20:30 21:-20 24:45")
    print()
    print("  rel <deg>")
    print("      Selected motors move by same relative delta.")
    print()
    print("  relv <id:deg> <id:deg> ...")
    print("      Relative deltas per motor at the same time.")
    print("      Example: relv 20:10 23:-15 25:30")
    print()
    print("  home")
    print("      Selected motors return to zero together.")
    print()
    print("  home all")
    print("      All motors return to zero together.")
    print()
    print("  show")
    print("      Show selected/speed/steps/dir.")
    print()
    print("  q")
    print("      Quit.")
    print()


def show_settings(selected_ids, speed_by_id, steps_by_id):
    print()
    print(f"selected = {selected_ids}")
    print()
    for motor_id in ALL_MOTOR_IDS:
        print(
            f"M{motor_id}: "
            f"speed={speed_by_id[motor_id]:.2f} deg/s, "
            f"steps={steps_by_id[motor_id]}, "
            f"dir={DIRECTION_SIGN[motor_id]}"
        )


def parse_id_list(parts):
    ids = []

    for p in parts:
        motor_id = int(p)

        if motor_id not in ALL_MOTOR_IDS:
            raise RuntimeError(f"Unknown motor ID: {motor_id}")

        ids.append(motor_id)

    return ids


def parse_id_deg_pairs(parts):
    targets = {}

    for item in parts:
        if ":" not in item:
            raise RuntimeError(f"Expected id:deg, got {item}")

        sid, sdeg = item.split(":", 1)
        motor_id = int(sid)
        deg = float(sdeg)

        if motor_id not in ALL_MOTOR_IDS:
            raise RuntimeError(f"Unknown motor ID: {motor_id}")

        targets[motor_id] = deg

    return targets


def interactive(bus, config):
    selected_ids = [20]

    speed_by_id = dict(DEFAULT_SPEED_DEG_S)
    steps_by_id = dict(DEFAULT_STEPS)

    software_state = {
        "damiao_user_deg": {
            23: 0.0,
            24: 0.0,
            25: 0.0,
        }
    }

    print_help()

    while True:
        raw = input("arm_group> ").strip().lower()

        if raw == "":
            continue

        parts = raw.split()
        cmd = parts[0]

        try:
            if cmd == "q":
                break

            elif cmd == "help":
                print_help()

            elif cmd == "status":
                status_all(bus, config, software_state, speed_by_id, steps_by_id)

            elif cmd == "setup_dm":
                setup_all_damiao(bus)

            elif cmd == "show":
                show_settings(selected_ids, speed_by_id, steps_by_id)

            elif cmd == "select":
                if len(parts) < 2:
                    print("Usage: select <ids...> or select all")
                    continue

                if parts[1] == "all":
                    selected_ids = ALL_MOTOR_IDS.copy()
                else:
                    selected_ids = parse_id_list(parts[1:])

                print(f"selected = {selected_ids}")

            elif cmd == "speed":
                if len(parts) != 3:
                    print("Usage: speed <id|all> <deg_s>")
                    continue

                value = float(parts[2])

                if parts[1] == "all":
                    for motor_id in ALL_MOTOR_IDS:
                        speed_by_id[motor_id] = value
                    print(f"speed all = {value:.2f} deg/s")
                else:
                    motor_id = int(parts[1])
                    if motor_id not in ALL_MOTOR_IDS:
                        print("Unknown motor ID")
                        continue
                    speed_by_id[motor_id] = value
                    print(f"speed M{motor_id} = {value:.2f} deg/s")

            elif cmd == "steps":
                if len(parts) != 3:
                    print("Usage: steps <id|all> <n>")
                    continue

                value = int(clamp(int(parts[2]), MIN_STEPS, MAX_STEPS))

                if parts[1] == "all":
                    for motor_id in ALL_MOTOR_IDS:
                        steps_by_id[motor_id] = value
                    print(f"steps all = {value}")
                else:
                    motor_id = int(parts[1])
                    if motor_id not in ALL_MOTOR_IDS:
                        print("Unknown motor ID")
                        continue
                    steps_by_id[motor_id] = value
                    print(f"steps M{motor_id} = {value}")

            elif cmd == "dir":
                if len(parts) != 3:
                    print("Usage: dir <id> <1|-1>")
                    continue

                motor_id = int(parts[1])
                value = int(parts[2])

                if motor_id not in ALL_MOTOR_IDS:
                    print("Unknown motor ID")
                    continue

                if value not in (-1, 1):
                    print("Direction must be 1 or -1")
                    continue

                DIRECTION_SIGN[motor_id] = value
                print(f"dir M{motor_id} = {value}")

            elif cmd == "move":
                if len(parts) != 2:
                    print("Usage: move <deg>")
                    continue

                target = float(parts[1])
                targets = {motor_id: target for motor_id in selected_ids}

                plan = build_multi_plan(bus, config, targets, software_state)
                execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state)

            elif cmd == "movev":
                if len(parts) < 2:
                    print("Usage: movev <id:deg> <id:deg> ...")
                    continue

                targets = parse_id_deg_pairs(parts[1:])

                plan = build_multi_plan(bus, config, targets, software_state)
                execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state)

            elif cmd == "rel":
                if len(parts) != 2:
                    print("Usage: rel <deg>")
                    continue

                delta = float(parts[1])
                targets = {}

                for motor_id in selected_ids:
                    current = get_current_user_deg(bus, config, motor_id, software_state)
                    targets[motor_id] = current + delta

                plan = build_multi_plan(bus, config, targets, software_state)
                execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state)

            elif cmd == "relv":
                if len(parts) < 2:
                    print("Usage: relv <id:deg> <id:deg> ...")
                    continue

                deltas = parse_id_deg_pairs(parts[1:])
                targets = {}

                for motor_id, delta in deltas.items():
                    current = get_current_user_deg(bus, config, motor_id, software_state)
                    targets[motor_id] = current + delta

                plan = build_multi_plan(bus, config, targets, software_state)
                execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state)

            elif cmd == "home":
                if len(parts) == 2 and parts[1] == "all":
                    ids = ALL_MOTOR_IDS.copy()
                else:
                    ids = selected_ids.copy()

                targets = {motor_id: 0.0 for motor_id in ids}

                plan = build_multi_plan(bus, config, targets, software_state)
                execute_multi_plan(bus, plan, speed_by_id, steps_by_id, software_state)

            else:
                print("Unknown command. Type help.")

        except KeyboardInterrupt:
            print()
            print("Interrupted command")
        except Exception as e:
            print(f"ERROR: {e}")


def main():
    print("ARM 6 MOTOR GROUP NON-BLOCKING CONTROL")
    print("Zero pose = arm_zero_config_6motors.json")
    print("Convention: clockwise = minus, counter-clockwise = plus")
    print("Selected motors move together in one shared loop.")
    print()

    config = load_config()
    bus = open_bus()

    try:
        interactive(bus, config)

    finally:
        bus.shutdown()
        print("CAN closed")


if __name__ == "__main__":
    main()

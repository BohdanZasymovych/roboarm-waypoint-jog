#!/usr/bin/env python3

import sys
import time
import threading
from pathlib import Path

import pygame

PROJECT = str(Path(__file__).resolve().parent)
LEGACY = PROJECT + "/tools_legacy"
ZERO_CONFIG = PROJECT + "/robot_config/arm_zero_config_6motors.json"

sys.path.insert(0, LEGACY)
import arm_6motor_group_nonblocking_control as old


MOTORS = [20, 21, 22, 23, 24, 25]
STEADYWIN = [20, 21, 22]
DAMIAO = [23, 24, 25]

# M20 enabled until separate calibration.
ENABLED_MOTORS = [20, 21, 22, 23, 24, 25]

BTN_L1 = 4
BTN_R1 = 5

AXIS_LX = 0
AXIS_LY = 1
AXIS_L2 = 2
AXIS_RX = 3
AXIS_RY = 4
AXIS_R2 = 5

DEADBAND = 0.12

CONTROL_HZ = 80.0
CONTROL_DT = 1.0 / CONTROL_HZ

# During this window after startup, no motor command is allowed.
# This prevents any accidental movement during initialization.
STARTUP_COMMAND_BLOCK_S = 1.0

# Faster than previous safe version, but still controlled.
MAX_SPEED_DEG_S = {
    20: 10.0,
    21: 24.0,
    22: 24.0,
    23: 30.0,
    24: 30.0,
    25: 30.0,
}

# Absolute max target increment per tick.
MAX_STEP_DEG = {
    20: 0.12,
    21: 0.30,
    22: 0.30,
    23: 0.38,
    24: 0.38,
    25: 0.38,
}

# Velocity smoothing. Bigger = faster reaction, smaller = smoother.
VEL_ALPHA = {
    20: 0.08,
    21: 0.14,
    22: 0.14,
    23: 0.16,
    24: 0.16,
    25: 0.16,
}

LIMIT_DEG = {
    20: [-180.0, 180.0],
    21: [-180.0, 180.0],
    22: [-180.0, 180.0],
    23: [-120.0, 120.0],
    24: [-120.0, 120.0],
    25: [-120.0, 120.0],
}

MOTOR_SIGN = {
    20: +1.0,
    21: +1.0,
    22: +1.0,
    23: +1.0,
    24: +1.0,
    25: +1.0,
}

DAMIAO_POSVEL_SPEED_DEG_S = {
    23: 36.0,
    24: 36.0,
    25: 36.0,
}

# Do not send periodic hold commands while joystick is neutral.
# This prevents hidden return-to-zero behavior on joints like M25.
HOLD_REFRESH_HZ = 0.0
HOLD_REFRESH_DT = 999999.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def dz(v):
    v = float(v)
    if abs(v) < DEADBAND:
        return 0.0
    return clamp(v, -1.0, 1.0)


def trigger01(v):
    return clamp((float(v) + 1.0) * 0.5, 0.0, 1.0)


class SharedCommand:
    def __init__(self):
        self.lock = threading.Lock()
        self.cmd = {m: 0.0 for m in MOTORS}
        self.stop = False

    def set_cmd(self, cmd):
        with self.lock:
            self.cmd = dict(cmd)

    def get_cmd(self):
        with self.lock:
            return dict(self.cmd)

    def request_stop(self):
        with self.lock:
            self.stop = True

    def should_stop(self):
        with self.lock:
            return self.stop


class MotorWorker:
    def __init__(self, shared):
        self.shared = shared

        old.CONFIG_PATH = ZERO_CONFIG
        old.MIN_STEPS = 1
        old.GLOBAL_TICK_S = 0.002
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

        print("Skipping automatic Damiao setup on startup.")
        print("No enable/mode/target command is sent during initialization.")

        self.current_deg = {}
        self.target_deg = {}
        self.filtered_vel = {m: 0.0 for m in ENABLED_MOTORS}
        self.last_sent_t = {m: 0.0 for m in ENABLED_MOTORS}

        self.read_start_pose()
        self.command_enable_time = time.time() + STARTUP_COMMAND_BLOCK_S

    def read_start_pose(self):
        print()
        print("Reading startup pose only for enabled motors.")
        print("No home. No zero. No automatic movement.")
        print("Startup position becomes target position for every joint.")
        print()

        missing = []

        for mid in ENABLED_MOTORS:
            try:
                deg = float(
                    old.get_current_user_deg(
                        self.bus,
                        self.config,
                        mid,
                        self.software_state,
                    )
                )

                lo, hi = LIMIT_DEG[mid]
                deg = clamp(deg, lo, hi)

                self.current_deg[mid] = deg
                self.target_deg[mid] = deg

                if mid in DAMIAO:
                    self.software_state["damiao_user_deg"][mid] = deg

                print(f"  START/TARGET M{mid}: {deg:+.3f} deg")

            except Exception as exc:
                print(f"  ERROR M{mid}: cannot read startup pose: {exc}")
                missing.append(mid)

        if missing:
            raise RuntimeError(f"Startup pose read failed for enabled motors: {missing}")

        print()
        print("Startup targets latched. No joint has target=0 unless it physically started at 0.")
        print()

    def steadywin_user_deg_to_counts(self, mid, user_deg):
        internal_deg = old.to_internal_deg(mid, user_deg)
        zero_counts = self.config["steadywin"][str(mid)]["zero_counts"]
        return zero_counts + old.deg_to_counts(internal_deg)

    def send_steadywin_target(self, mid, target_deg):
        counts = self.steadywin_user_deg_to_counts(mid, target_deg)
        old.steadywin_send_counts(self.bus, mid, counts)
        self.current_deg[mid] = target_deg

    def send_damiao_target(self, mid, target_deg):
        internal_deg = old.to_internal_deg(mid, target_deg)
        target_rad = old.deg_to_rad(internal_deg)
        speed_rad_s = old.deg_to_rad(DAMIAO_POSVEL_SPEED_DEG_S[mid])

        old.damiao_send_posvel(
            self.bus,
            mid,
            target_rad,
            speed_rad_s,
        )

        self.current_deg[mid] = target_deg
        self.software_state["damiao_user_deg"][mid] = target_deg

    def compute_velocity(self, mid, axis_cmd):
        desired_vel = float(axis_cmd) * MOTOR_SIGN[mid] * MAX_SPEED_DEG_S[mid]
        alpha = VEL_ALPHA[mid]

        old_vel = self.filtered_vel[mid]
        new_vel = old_vel + alpha * (desired_vel - old_vel)

        # If joystick is neutral, decay smoothly to zero velocity.
        if abs(axis_cmd) < 0.05 and abs(new_vel) < 0.03:
            new_vel = 0.0

        self.filtered_vel[mid] = new_vel
        return new_vel

    def update_target_from_velocity(self, mid, vel_deg_s):
        if abs(vel_deg_s) <= 1e-6:
            return False

        step = vel_deg_s * CONTROL_DT
        step = clamp(step, -MAX_STEP_DEG[mid], +MAX_STEP_DEG[mid])

        if abs(step) <= 1e-6:
            return False

        current_target = self.target_deg[mid]
        lo, hi = LIMIT_DEG[mid]

        next_target = clamp(current_target + step, lo, hi)
        actual_step = next_target - current_target

        if abs(actual_step) > MAX_STEP_DEG[mid] + 1e-6:
            print(
                f"SKIP M{mid}: unsafe step target={current_target:+.3f} "
                f"next={next_target:+.3f} step={actual_step:+.3f}",
                " " * 20,
                end="\r",
            )
            return False

        self.target_deg[mid] = next_target
        return True

    def should_refresh_hold(self, mid, now):
        return now - self.last_sent_t[mid] >= HOLD_REFRESH_DT

    def send_target(self, mid):
        target = self.target_deg[mid]

        # Hard rule: no hidden zero return.
        # Target is always initialized from startup pose and only changes by joystick velocity.
        if mid not in self.target_deg:
            raise RuntimeError(f"M{mid} has no latched target. Refusing to command.")

        if mid in STEADYWIN:
            self.send_steadywin_target(mid, target)
        elif mid in DAMIAO:
            self.send_damiao_target(mid, target)

        self.last_sent_t[mid] = time.time()

    def send_tick(self, cmd):
        now = time.time()
        moved = {}

        # Initialization guard: no commands are sent during startup.
        if now < self.command_enable_time:
            return moved

        for mid in ENABLED_MOTORS:
            axis_cmd = float(cmd.get(mid, 0.0))

            vel = self.compute_velocity(mid, axis_cmd)
            target_changed = self.update_target_from_velocity(mid, vel)

            # Send only when joystick changes target.
            # Neutral joystick must not generate init/hold/zero movement.
            if target_changed:
                self.send_target(mid)
                moved[mid] = self.target_deg[mid]

        if moved:
            try:
                old.drain(self.bus, 0.0005)
            except Exception:
                pass

        return moved

    def ensure_damiao_ready(self):
        print()
        print("Preparing Damiao for joystick control...")
        print("This is done after startup pose latch; no zero target is sent.")

        try:
            old.setup_all_damiao(self.bus)

            for mid in DAMIAO:
                if mid in self.target_deg:
                    # Після setup повторно не шлемо target.
                    # Тільки оновлюємо software_state, щоб direct POSVEL стартував від latch target.
                    self.software_state["damiao_user_deg"][mid] = self.target_deg[mid]

            print("Damiao POSVEL setup done.")
            print()

        except Exception as exc:
            print(f"WARN: Damiao setup failed: {exc}")
            print()

    def loop(self):
        print("ARM GAMEPAD VELOCITY JOG")
        print("No planner. No home. No zero. No absolute target from joystick.")
        print("Each joint target is initialized from physical startup pose.")
        print("M20 enabled: L2 / L1, relative velocity only.")
        print()
        print("Mapping:")
        print("  M21: left stick Y")
        print("  M22: right stick Y")
        print("  M23: left stick X")
        print("  M24: right stick X")
        print("  M25: R2 / R1")
        print()
        print("Ctrl+C to stop")
        print()

        period = CONTROL_DT
        last_print = 0.0

        while not self.shared.should_stop():
            t0 = time.time()

            cmd = self.shared.get_cmd()
            self.send_tick(cmd)

            now = time.time()
            if now - last_print > 0.12:
                active = {
                    m: round(cmd.get(m, 0.0), 2)
                    for m in ENABLED_MOTORS
                    if abs(cmd.get(m, 0.0)) > 0.05
                }
                target = {
                    m: round(self.target_deg[m], 2)
                    for m in ENABLED_MOTORS
                }
                vel = {
                    m: round(self.filtered_vel[m], 2)
                    for m in ENABLED_MOTORS
                    if abs(self.filtered_vel[m]) > 0.05
                }
                print("active:", active, "vel:", vel, "target:", target, " " * 20, end="\r")
                last_print = now

            elapsed = time.time() - t0
            sleep_s = period - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)

    def close(self):
        try:
            self.bus.shutdown()
        except Exception:
            pass


class GamepadReader:
    def __init__(self, shared):
        self.shared = shared

        pygame.init()
        pygame.joystick.init()

        count = pygame.joystick.get_count()
        print("pygame joystick count:", count)

        if count == 0:
            raise RuntimeError("No gamepad detected by pygame")

        for i in range(count):
            joy = pygame.joystick.Joystick(i)
            joy.init()
            print(f"  joystick {i}: {joy.get_name()} axes={joy.get_numaxes()} buttons={joy.get_numbuttons()}")

        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()

        print("Using gamepad:", self.joy.get_name())
        print("axes:", self.joy.get_numaxes(), "buttons:", self.joy.get_numbuttons())

        self.calibrate_neutral_axes()
        self.wait_neutral()

    def axis_raw(self, idx):
        if idx >= self.joy.get_numaxes():
            return 0.0
        return float(self.joy.get_axis(idx))

    def button(self, idx):
        if idx >= self.joy.get_numbuttons():
            return 0
        return int(self.joy.get_button(idx))

    def calibrate_neutral_axes(self):
        print()
        print("Calibrating joystick neutral axes...")
        print("Do not touch sticks/triggers.")

        samples = {
            AXIS_LX: [],
            AXIS_LY: [],
            AXIS_RX: [],
            AXIS_RY: [],
            AXIS_L2: [],
            AXIS_R2: [],
        }

        for _ in range(50):
            pygame.event.pump()
            for idx in samples:
                samples[idx].append(self.axis_raw(idx))
            time.sleep(0.01)

        self.axis_base = {}
        for idx, values in samples.items():
            self.axis_base[idx] = sum(values) / len(values)

        print("Axis neutral baseline:")
        print(f"  LX axis {AXIS_LX}: {self.axis_base[AXIS_LX]:+.4f}")
        print(f"  LY axis {AXIS_LY}: {self.axis_base[AXIS_LY]:+.4f}")
        print(f"  RX axis {AXIS_RX}: {self.axis_base[AXIS_RX]:+.4f}")
        print(f"  RY axis {AXIS_RY}: {self.axis_base[AXIS_RY]:+.4f}")
        print(f"  L2 axis {AXIS_L2}: {self.axis_base[AXIS_L2]:+.4f}")
        print(f"  R2 axis {AXIS_R2}: {self.axis_base[AXIS_R2]:+.4f}")
        print()

    def axis_centered(self, idx):
        raw = self.axis_raw(idx)
        base = self.axis_base.get(idx, 0.0)

        # Subtract real neutral value. This kills hidden drift on M24/RX.
        value = raw - base

        # Normalize roughly back to [-1, +1].
        if value > 0:
            denom = max(1e-6, 1.0 - base)
        else:
            denom = max(1e-6, 1.0 + base)

        return clamp(value / denom, -1.0, 1.0)

    def trigger_centered(self, idx):
        raw = self.axis_raw(idx)
        base = self.axis_base.get(idx, -1.0)

        # Standard trigger: neutral -1, pressed +1.
        if base < -0.8:
            return trigger01(raw)

        # Other controllers: neutral around 0.
        denom = max(1e-6, 1.0 - base)
        return clamp((raw - base) / denom, 0.0, 1.0)

    def read_cmd(self):
        pygame.event.pump()

        lx = dz(self.axis_centered(AXIS_LX))
        ly = dz(self.axis_centered(AXIS_LY))
        rx = dz(self.axis_centered(AXIS_RX))
        ry = dz(self.axis_centered(AXIS_RY))

        l2 = self.trigger_centered(AXIS_L2)
        r2 = self.trigger_centered(AXIS_R2)

        l1 = float(self.button(BTN_L1))
        r1 = float(self.button(BTN_R1))

        return {
            20: clamp(+l2 - l1, -1.0, 1.0),
            21: clamp(-ly, -1.0, 1.0),
            22: clamp(-ry, -1.0, 1.0),
            23: clamp(+lx, -1.0, 1.0),
            24: clamp(+rx, -1.0, 1.0),
            25: clamp(+r2 - r1, -1.0, 1.0),
        }

    def is_neutral(self):
        cmd = self.read_cmd()
        return all(abs(cmd.get(m, 0.0)) < 0.10 for m in ENABLED_MOTORS)

    def wait_neutral(self):
        print()
        print("Waiting for joystick neutral...")
        print("Release all sticks/triggers/buttons.")

        stable = 0

        while stable < 20:
            if self.is_neutral():
                stable += 1
            else:
                stable = 0
                cmd = self.read_cmd()
                active = {m: round(cmd[m], 3) for m in ENABLED_MOTORS if abs(cmd[m]) >= 0.10}
                if active:
                    print("not neutral:", active, " " * 20, end="\r")

            time.sleep(0.02)

        print()
        print("Joystick neutral confirmed.")
        print()

    def ensure_damiao_ready(self):
        print()
        print("Preparing Damiao for joystick control...")
        print("This is done after startup pose latch; no zero target is sent.")

        try:
            old.setup_all_damiao(self.bus)

            for mid in DAMIAO:
                if mid in self.target_deg:
                    # Після setup повторно не шлемо target.
                    # Тільки оновлюємо software_state, щоб direct POSVEL стартував від latch target.
                    self.software_state["damiao_user_deg"][mid] = self.target_deg[mid]

            print("Damiao POSVEL setup done.")
            print()

        except Exception as exc:
            print(f"WARN: Damiao setup failed: {exc}")
            print()

    def loop(self):
        while not self.shared.should_stop():
            self.shared.set_cmd(self.read_cmd())
            time.sleep(0.005)

    def close(self):
        pygame.quit()


def main():
    shared = SharedCommand()
    worker = None
    reader = None

    try:
        worker = MotorWorker(shared)
        reader = GamepadReader(shared)

        worker.ensure_damiao_ready()

        t = threading.Thread(target=worker.loop, daemon=True)
        t.start()

        reader.loop()

    except KeyboardInterrupt:
        pass

    finally:
        shared.request_stop()
        time.sleep(0.2)

        if worker is not None:
            worker.close()

        if reader is not None:
            reader.close()

        print()
        print("CAN closed")


if __name__ == "__main__":
    main()

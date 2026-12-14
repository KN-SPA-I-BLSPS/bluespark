#!/usr/bin/env python3
"""
motor_test.py - spin each thruster on its own, one after another.

Standalone: talks MAVLink straight to the Pixhawk (pymavlink), no ROS, no ./bs.
For every motor it prints which one it is (e.g. "FRONT RIGHT"), runs it for
5 s, stops it for 2 s, then goes to the next one. Disarms at the end and on
Ctrl+C.

THE THRUSTERS SPIN. Stop the stack first (./bs stop / docker compose down):
mavros must not be using the same serial port at the same time.

Run on the Pi:
    python3 tools/motor_test.py                     # needs: pip install pymavlink
    # or with the pymavlink from the robot's image:
    docker run --rm -it --device /dev/ttyAMA0 -v "$PWD/tools:/tools:ro" \\
        ghcr.io/kn-spa-i-blsps/bluespark:latest python3 /tools/motor_test.py

Options:
    --only 1 3          only these motors
    --pwm 1550          gentler (1500 = stop, default 1600)
    --seconds 5 --pause 2
    --device /dev/ttyACM0 --baud 115200   (Pixhawk over USB)
    --device tcp:127.0.0.1:5760           (ArduSub SITL)

How: ArduSub's motor test (MAV_CMD_DO_MOTOR_TEST), so exactly one output spins.
ArduSub rules (ArduSub/motors.cpp): the vehicle must be armed; the motor is
the 0-based output (MOT_1 = 0); the command must keep coming at >= 2 Hz, after
0.5 s without one ArduSub ends the test, disarms and refuses a new motor test
for 10 s.
"""

import argparse
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink is missing: pip install pymavlink (or run it in the docker image, see the top of this file)")

# Motor number = Pixhawk motor output (MOT_n / SERVOn). Names = BlueROV2
# "vectored" frame layout. If a different thruster spins than the one
# printed, fix the names here (or the wiring).
MOTOR_NAMES = {
    1: "front right",
    2: "front left",
    3: "back right",
    4: "back left",
    5: "vertical left",
    6: "vertical right",
}

MANUAL = 19  # ArduSub custom mode number
FRAMES = {0: "BlueROV1", 1: "Vectored", 2: "Vectored 6DOF", 3: "Vectored 6DOF 90",
          4: "SimpleROV-3", 5: "SimpleROV-4", 6: "SimpleROV-5", 7: "Custom"}  # FRAME_CONFIG
NEUTRAL = 1500
PWM_MIN, PWM_MAX = 1100, 1900
COMMAND_PERIOD = 0.1  # motor test command every 0.1 s (ArduSub needs >= 2 Hz)
GCS_PERIOD = 0.5      # our heartbeat + neutral pilot input (keeps the failsafes quiet)

M = mavutil.mavlink


class Sub:
    def __init__(self, device, baud):
        print(f"Connecting to {device} ...", flush=True)
        self.link = mavutil.mavlink_connection(device, baud=baud, source_system=255,
                                               source_component=M.MAV_COMP_ID_MISSIONPLANNER)
        self.armed = False
        self.mode = None
        self.rejected = None  # last MAV_RESULT of a rejected motor test
        self.accepted = 0     # accepted motor test commands
        self.params = {}
        self.last_text = None
        self.outputs = None   # last SERVO_OUTPUT_RAW (what the Pixhawk really outputs)
        self.next_gcs = 0.0

    def wait_heartbeat(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.keep_alive()
            msg = self.link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg and msg.get_srcComponent() == M.MAV_COMP_ID_AUTOPILOT1 \
                    and msg.type != M.MAV_TYPE_GCS:
                self.link.target_system = msg.get_srcSystem()
                self.link.target_component = msg.get_srcComponent()
                self._heartbeat(msg)
                return True
        return False

    def _heartbeat(self, msg):
        self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        self.mode = msg.custom_mode

    def keep_alive(self):
        """Our GCS heartbeat + neutral pilot input, twice a second."""
        now = time.monotonic()
        if now < self.next_gcs:
            return
        self.next_gcs = now + GCS_PERIOD
        self.link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if self.link.target_system:
            # x, y, r = 0 and z = 500 are the neutral sticks for ArduSub
            self.link.mav.manual_control_send(self.link.target_system, 0, 0, 500, 0, 0)

    def pump(self, seconds, until=None):
        """Read messages for `seconds` (or until until() is true), print the
        Pixhawk's text messages. Returns until() (or True)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.keep_alive()
            msg = self.link.recv_match(blocking=True, timeout=0.05)
            if msg is not None:
                self._handle(msg)
            if until is not None and until():
                return True
        return until() if until is not None else True

    def _handle(self, msg):
        kind = msg.get_type()
        if kind == "HEARTBEAT" and msg.get_srcSystem() == self.link.target_system \
                and msg.get_srcComponent() == M.MAV_COMP_ID_AUTOPILOT1:
            self._heartbeat(msg)
        elif kind == "SERVO_OUTPUT_RAW" and msg.port == 0:
            self.outputs = msg
        elif kind == "STATUSTEXT":
            if msg.text != self.last_text:  # not the same line over and over
                print(f"    Pixhawk: {msg.text}", flush=True)
            self.last_text = msg.text
        elif kind == "PARAM_VALUE":
            self.params[msg.param_id] = msg.param_value
        elif kind == "COMMAND_ACK" and msg.command == M.MAV_CMD_DO_MOTOR_TEST:
            if msg.result == M.MAV_RESULT_ACCEPTED:
                self.accepted += 1
            else:
                self.rejected = msg.result

    def command(self, command, *params):
        params = (list(params) + [0] * 7)[:7]
        self.link.mav.command_long_send(self.link.target_system, self.link.target_component,
                                        command, 0, *params)

    def request_outputs(self):
        """Ask for SERVO_OUTPUT_RAW at 5 Hz."""
        self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 200000)

    def output(self, motor):
        """PWM the Pixhawk outputs on SERVO<motor>, None if unknown."""
        if self.outputs is None or self.outputs._timestamp < time.time() - 1.0:
            return None
        return getattr(self.outputs, f"servo{motor}_raw", None)

    def param(self, name, timeout=3.0):
        self.link.mav.param_request_read_send(self.link.target_system, self.link.target_component,
                                              name.encode(), -1)
        self.pump(timeout, lambda: name in self.params)
        return self.params.get(name)

    def link_check(self, seconds=2.0):
        """Listen for a while. Lost / broken messages mostly mean that a second
        program (mavros of ./bs) reads the same serial port. Returns a warning or None."""
        count0, loss0 = self.link.mav_count, self.link.mav_loss
        errors0 = self.link.mav.total_receive_errors
        self.pump(seconds)
        count = self.link.mav_count - count0
        loss = self.link.mav_loss - loss0
        errors = self.link.mav.total_receive_errors - errors0
        if count + loss == 0:
            return "no messages from the Pixhawk at all"
        if loss > 0.05 * (count + loss) or errors > 2:
            return (f"the link loses messages ({loss} lost, {errors} broken, {count} OK in "
                    f"{seconds:g} s). Is the stack running on the same port? Stop it: ./bs stop")
        return None

    def set_manual(self):
        self.link.mav.set_mode_send(self.link.target_system,
                                    M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MANUAL)
        return self.pump(3.0, lambda: self.mode == MANUAL)

    def set_armed(self, armed, timeout=5.0):
        """Sends the (dis)arm command every 3 s until it works or timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1 if armed else 0)
            if self.pump(min(3.0, end - time.monotonic()), lambda: self.armed == armed):
                return True
        return self.armed == armed

    def start_test(self, motor, timeout=15.0):
        """Start ArduSub's motor test with `motor` at 1500 and wait until the
        Pixhawk ACCEPTS it (an answer can take a while on a 57600 link).
        Right after a previous run ArduSub refuses it for 10 s: wait that out."""
        self.accepted, self.rejected = 0, None
        end = time.monotonic() + timeout
        next_send, told = 0.0, False
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + COMMAND_PERIOD
                self._motor_command(motor, NEUTRAL)
            self.pump(0.02)
            if self.accepted:
                return True
            if self.rejected is not None and not told:
                print(f"    The Pixhawk refuses the motor test, retrying for {timeout:g} s "
                      "(right after a previous run it needs 10 s) ...", flush=True)
                told = True
            if not self.armed:
                return False
        return False

    def _motor_command(self, motor, pwm):
        self.command(M.MAV_CMD_DO_MOTOR_TEST, motor - 1, M.MOTOR_TEST_THROTTLE_PWM,
                     pwm, 0, 0, M.MOTOR_TEST_ORDER_BOARD)

    def spin(self, motor, pwm, seconds):
        """Hold `motor` (1-based) at `pwm` for `seconds`. Returns (ok, text)."""
        self.rejected, self.accepted = None, 0
        end = time.monotonic() + seconds
        next_send = 0.0
        seen = set()
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + COMMAND_PERIOD
                self._motor_command(motor, pwm)
            self.pump(0.02)
            if self.output(motor) is not None:
                seen.add(self.output(motor))
            if self.rejected is not None:
                return False, f"rejected by the Pixhawk (MAV_RESULT {self.rejected})"
            if not self.armed:
                return False, "the Pixhawk disarmed"
        if not self.accepted:
            return False, "no answer from the Pixhawk"
        if not seen:
            return True, f"{pwm} for {seconds:g} s (no SERVO_OUTPUT_RAW to confirm the output)"
        if pwm not in seen:
            return False, f"sent {pwm}, but the Pixhawk outputs SERVO{motor} = {sorted(seen)}"
        return True, f"{pwm} for {seconds:g} s, Pixhawk output SERVO{motor} = {pwm}"


def main():
    parser = argparse.ArgumentParser(description="Spin each thruster on its own, one after another.")
    parser.add_argument("--device", default="/dev/ttyAMA0",
                        help="pymavlink connection: serial port or e.g. tcp:127.0.0.1:5760 (default /dev/ttyAMA0)")
    parser.add_argument("--baud", type=int, default=57600, help="serial baud rate (default 57600)")
    parser.add_argument("--pwm", type=int, default=1600, help="PWM while spinning (1500 = stop, default 1600)")
    parser.add_argument("--seconds", type=float, default=5.0, help="spin time per motor (default 5)")
    parser.add_argument("--pause", type=float, default=2.0, help="pause between motors (default 2)")
    parser.add_argument("--only", type=int, nargs="+", metavar="N", help="only these motors, e.g. --only 1 3")
    args = parser.parse_args()

    if not PWM_MIN <= args.pwm <= PWM_MAX:
        sys.exit(f"--pwm {args.pwm} out of range {PWM_MIN}-{PWM_MAX}")
    motors = args.only or sorted(MOTOR_NAMES)
    unknown = [m for m in motors if m not in MOTOR_NAMES]
    if unknown:
        sys.exit(f"Unknown motor(s) {unknown}, use: {sorted(MOTOR_NAMES)}")

    print("Motor test: THE THRUSTERS WILL SPIN, one at a time "
          f"({args.pwm} for {args.seconds:g} s, {args.pause:g} s pause). Ctrl+C = stop + disarm.",
          flush=True)
    sub = Sub(args.device, args.baud)
    if not sub.wait_heartbeat(15.0):
        sys.exit("No heartbeat from the Pixhawk within 15 s. Check the wires / --device / --baud, "
                 "and that the stack (mavros) is stopped.")
    print(f"Connected (system {sub.link.target_system}).", flush=True)
    sub.request_outputs()
    problem = sub.link_check()
    if problem:
        print(f"WARNING: {problem}", flush=True)
    frame = sub.param("FRAME_CONFIG")
    print(f"Frame: {FRAMES.get(int(frame), frame) if frame is not None else 'unknown (no answer)'} "
          f"(FRAME_CONFIG {frame if frame is None else int(frame)})", flush=True)

    results = []
    try:
        if not sub.set_manual():
            print("WARNING: the Pixhawk did not switch to MANUAL, continuing anyway.", flush=True)
        print("Arming (up to 30 s: a freshly powered Pixhawk is not ready at once) ...", flush=True)
        if not sub.set_armed(True, timeout=30.0):
            sys.exit("Could not arm (see the Pixhawk messages above).")
        print("Armed.", flush=True)
        if not sub.start_test(motors[0]):
            sys.exit("The Pixhawk does not accept the motor test (see its messages above). "
                     "No message from it? Then motor 1 is not a motor in this frame, or the "
                     "link loses messages (stack running? ./bs stop).")

        for i, motor in enumerate(motors):
            name = MOTOR_NAMES[motor]
            print(f"\n[{i + 1}/{len(motors)}] Testing motor {motor}: {name.upper()} "
                  f"({args.pwm} for {args.seconds:g} s)", flush=True)
            ok, text = sub.spin(motor, args.pwm, args.seconds)
            if text.startswith("rejected"):
                text += " - this output is probably not a motor in the Pixhawk's frame (see Frame above)"
            print(f"    {'OK  ' if ok else 'FAIL'} {text}", flush=True)
            results.append((motor, name, ok))
            if not sub.armed:
                print("The Pixhawk disarmed, stopping.", flush=True)
                break
            if i + 1 < len(motors):
                print(f"    Stopped. Next motor in {args.pause:g} s ...", flush=True)
                # Keep the test alive with this motor at 1500 (a rejected
                # command keeps it alive too), or ArduSub disarms after 0.5 s.
                sub.spin(motor, NEUTRAL, args.pause)
    except KeyboardInterrupt:
        print("\n>>> Interrupted.", flush=True)
    finally:
        disarmed = sub.set_armed(False)
        print(f"\n{'Disarmed.' if disarmed else 'COULD NOT CONFIRM THE DISARM - check the vehicle!'}",
              flush=True)

    print("\nSummary:")
    for motor, name, ok in results:
        print(f"  motor {motor} {name:<15} {'OK' if ok else 'FAIL'}")
    sys.exit(0 if results and all(ok for _, _, ok in results) and len(results) == len(motors) else 1)


if __name__ == "__main__":
    main()

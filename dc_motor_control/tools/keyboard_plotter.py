#!/usr/bin/env python3
"""Keyboard teleoperation and encoder plots over the board's USB-UART bridge."""
import argparse
from collections import deque
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Sample:
    time_us: int
    count: int
    counts_s: float
    a: int
    b: int
    mode: str
    duty: int
    timed_out: bool


class Decoder:
    """Bound memory and resynchronize on newlines after boot noise or bad data."""

    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, data):
        samples = []
        for byte in data:
            if byte == 10:
                if not self.discarding:
                    sample = self.parse(bytes(self.buffer))
                    if sample is not None:
                        samples.append(sample)
                self.buffer.clear()
                self.discarding = False
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) > 192:
                    self.buffer.clear()
                    self.discarding = True
        return samples

    @staticmethod
    def parse(line):
        try:
            fields = line.decode("ascii").strip().split(",")
            if len(fields) != 9 or fields[0] != "D":
                return None
            _, stamp, count, rate, a, b, mode, duty, expired = fields
            sample = Sample(int(stamp), int(count), float(rate), int(a), int(b),
                            mode, int(duty), bool(int(expired)))
            if (sample.time_us < 0 or not math.isfinite(sample.counts_s)
                    or sample.a not in (0, 1) or sample.b not in (0, 1)
                    or mode not in ("forward", "backward", "brake")
                    or not 0 <= sample.duty <= 100 or expired not in ("0", "1")):
                return None
            return sample
        except (ValueError, UnicodeError):
            return None


KEY_COMMANDS = {"w": b"w", "f": b"w", "s": b"s", "r": b"s",
                " ": b"b", "space": b"b", "b": b"b"}
COMMAND_NAMES = {b"w": "forward", b"s": "backward", b"b": "brake"}


class CommandGate:
    """A missing telemetry stream or board restart clears the motion request."""

    def __init__(self):
        self.command = b"b"
        self.received_at = None
        self.device_time = None

    def fresh(self, now):
        return self.received_at is not None and now - self.received_at < 0.5

    def observe(self, sample, now):
        if self.device_time is not None and sample.time_us < self.device_time:
            self.command = b"b"
        self.device_time = sample.time_us
        self.received_at = now

    def key(self, key, now):
        command = KEY_COMMANDS.get(key.lower())
        if command is not None:
            self.command = command if self.fresh(now) else b"b"

    def output(self, now):
        if not self.fresh(now):
            self.command = b"b"
        return self.command


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB-UART serial port, e.g. /dev/ttyUSB0 or COM5")
    parser.add_argument("--counts-per-rev", type=float, default=0,
                        help="measured x4 counts per OUTPUT shaft revolution; enables RPM")
    parser.add_argument("--window", type=float, default=10, help="visible seconds (1..120)")
    parser.add_argument("--demo", action="store_true", help="simulate telemetry; never opens serial")
    args = parser.parse_args()
    if not args.demo and not args.port:
        parser.error("--port is required unless --demo is used")
    if args.demo and args.port:
        parser.error("choose --demo or --port")
    if not math.isfinite(args.counts_per_rev) or args.counts_per_rev < 0:
        parser.error("--counts-per-rev must be finite and nonnegative")
    if not math.isfinite(args.window) or not 1 <= args.window <= 120:
        parser.error("--window must be between 1 and 120 seconds")
    return args


def main():
    args = arguments()
    try:
        import matplotlib.pyplot as plt
    except ImportError as error:
        raise SystemExit("Install tools/requirements.txt in a virtual environment.") from error

    serial_port = None
    serial_errors = (OSError,)
    if not args.demo:
        try:
            import serial
        except ImportError as error:
            raise SystemExit("Install tools/requirements.txt in a virtual environment.") from error
        serial_errors = (OSError, serial.SerialException)
        try:
            # Configure before open; do not deliberately pulse the reset/boot lines.
            serial_port = serial.Serial(port=None, baudrate=115200, timeout=0,
                                        write_timeout=0.1)
            serial_port.dtr = False
            serial_port.rts = False
            serial_port.port = args.port
            serial_port.open()
            serial_port.reset_input_buffer()
            serial_port.write(b"b")
        except serial_errors as error:
            if serial_port is not None:
                serial_port.close()
            raise SystemExit(f"Cannot open serial port: {error}") from error

    # Disable Matplotlib shortcuts (notably 's' for save and 'f' for fullscreen).
    for setting in list(plt.rcParams):
        if setting.startswith("keymap."):
            plt.rcParams[setting] = []
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    fig.canvas.manager.set_window_title("DC motor encoder plotter")
    fig.suptitle("W/F forward   S/R backward   Space/B brake   Q/Esc quit\n"
                 "Click this plot window first. Motion stays selected until brake.")
    fig.subplots_adjust(top=0.83, bottom=0.12, hspace=0.25)
    status = fig.text(0.08, 0.88, "Waiting for telemetry; motor command: brake", fontsize=10)
    fig.text(0.08, 0.025, "SIMULATED DATA — no hardware connected" if args.demo else args.port)
    lines = [axes[0].plot([], [], label="x4 encoder count")[0],
             axes[1].plot([], [], label="speed")[0],
             axes[2].step([], [], where="post", label="A")[0],
             axes[2].step([], [], where="post", label="B + 1.5")[0]]
    axes[0].set_ylabel("Counts")
    axes[1].set_ylabel("RPM" if args.counts_per_rev else "Counts/s")
    axes[2].set_ylabel("Sampled A/B")
    axes[2].set_xlabel("ESP32 time (s)")
    axes[2].set_ylim(-0.2, 2.8)
    axes[2].legend(loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.3)
    history = deque(maxlen=math.ceil(args.window * 25) + 100)
    decoder, gate = Decoder(), CommandGate()
    last_sent = 0.0
    closed = False
    demo_start = time.monotonic()
    demo_count = 0.0
    last_demo = demo_start

    def close(_event=None):
        nonlocal closed
        if closed:
            return
        closed = True
        timer.stop()
        if serial_port is not None:
            try:
                serial_port.write(b"b")
            except serial_errors:
                pass  # Firmware expires the command even if USB is already gone.
            finally:
                serial_port.close()

    def key(event):
        if event.key in ("q", "escape"):
            close()
            plt.close(fig)
        elif event.key:
            gate.key(event.key, time.monotonic())

    def update():
        nonlocal last_sent, demo_count, last_demo
        if closed:
            return False
        now = time.monotonic()
        # Clear stale motion BEFORE processing new telemetry; no automatic resume.
        gate.output(now)
        try:
            if args.demo:
                direction = {b"w": 1, b"s": -1, b"b": 0}[gate.command]
                speed = direction * 1000.0
                demo_count += speed * (now - last_demo)
                last_demo = now
                count = round(demo_count)
                phase = ((0, 0), (1, 0), (1, 1), (0, 1))[count % 4]
                incoming = [Sample(round((now - demo_start) * 1e6), count, speed,
                                   *phase, COMMAND_NAMES[gate.command],
                                   25 if direction else 0, False)]
            else:
                incoming = decoder.feed(serial_port.read(4096))
            for sample in incoming:
                if gate.device_time is not None and sample.time_us < gate.device_time:
                    history.clear()
                gate.observe(sample, now)
                history.append(sample)
            command = gate.output(now)
            if serial_port is not None and now - last_sent >= 0.1:
                serial_port.write(command)
                last_sent = now
        except serial_errors as error:
            status.set_text(f"Serial error — firmware command expires: {error}")
            close()
            fig.canvas.draw_idle()
            return False

        fresh = gate.fresh(now)
        latest = history[-1] if history else None
        applied = latest.mode if latest and fresh else "unknown (telemetry missing)"
        status.set_text(f"Requested: {COMMAND_NAMES[command]}   Applied: {applied}"
                        + (f"   PWM: {latest.duty}%   Expired: {latest.timed_out}" if latest else ""))
        if history:
            stamp = history[-1].time_us / 1e6
            while history and history[0].time_us / 1e6 < stamp - args.window:
                history.popleft()
            times = [s.time_us / 1e6 for s in history]
            scale = 60 / args.counts_per_rev if args.counts_per_rev else 1
            values = ([s.count for s in history], [s.counts_s * scale for s in history],
                      [s.a for s in history], [s.b + 1.5 for s in history])
            for line, data in zip(lines, values):
                line.set_data(times, data)
            for axis in axes[:2]:
                axis.relim()
                axis.autoscale_view(scalex=False)
            axes[2].set_xlim(max(0, stamp - args.window), max(args.window, stamp))
        fig.canvas.draw_idle()
        return True

    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(update)
    fig.canvas.mpl_connect("key_press_event", key)
    fig.canvas.mpl_connect("close_event", close)
    timer.start()
    try:
        plt.show()
    finally:
        close()


if __name__ == "__main__":
    main()

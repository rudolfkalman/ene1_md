#!/usr/bin/env python3
"""Plot FOC USB logs from a saved file or directly from the serial port."""

import argparse
import math
import re
import time
from collections import deque
from datetime import datetime
from pathlib import Path

FOC_HZ = 20_000
FIELD = re.compile(r"\b([a-z][a-z0-9_]*)=(-?\d+(?:\.\d+)?)")
MAX_POINTS = 36_000  # Three minutes at the firmware's 5 ms log interval.


class FocLog:
    def __init__(self):
        self.points = deque(maxlen=MAX_POINTS)
        self.first_foc = None
        self.last_foc = None

    def add(self, line):
        if not line.lstrip().startswith("foc=") and "hall raw=" not in line:
            return False
        fields = {name: float(value) for name, value in FIELD.findall(line)}
        if "foc" not in fields:
            return False
        foc = int(fields["foc"])
        if self.last_foc is not None and foc < self.last_foc:
            # A USB reconnect after MCU reset starts a new run.
            self.points.clear()
            self.first_foc = None
        if self.first_foc is None:
            self.first_foc = foc
        self.last_foc = foc

        def value(name, scale=1.0):
            return fields.get(name, math.nan) / scale

        self.points.append({
            "t": (foc - self.first_foc) / FOC_HZ,
            "id": value("id_ma", 1000),
            "iq": value("iq_ma", 1000),
            "iq_ref": value("iqref_ma", 1000),
            "phase_peak": value("phase_peak_ma", 1000),
            "speed": value("speed_rpm"),
            "speed_ref": value("speed_ref_rpm"),
            "speed_raw": value("speed_raw_rpm"),
        })
        return True


def make_figure():
    global plt
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        raise SystemExit("matplotlib is required: python3 -m pip install matplotlib")
    figure, axes = plt.subplots(3, 1, sharex=True, figsize=(13, 9),
                               constrained_layout=True)
    figure.canvas.manager.set_window_title("FOC log")
    figure.suptitle("FOC USB log")
    specs = [
        ("Current", "A", (("iq", "Iq", "tab:blue"),
                            ("iq_ref", "Iq reference", "tab:orange"),
                            ("id", "Id", "tab:green"))),
        ("Phase current peak per log interval", "A",
         (("phase_peak", "Phase peak", "tab:red"),)),
        ("Mechanical angular speed", "rpm",
         (("speed", "Measured", "tab:blue"),
          ("speed_ref", "Reference", "tab:orange"),
          ("speed_raw", "Raw Hall", "tab:gray"))),
    ]
    lines = []
    for axis, (title, unit, series) in zip(axes, specs):
        axis.set_title(title, loc="left")
        axis.set_ylabel(unit)
        axis.grid(alpha=0.25)
        panel_lines = []
        for name, label, color in series:
            style = "--" if name == "speed_raw" else "-"
            line, = axis.plot([], [], style, color=color, label=label,
                              linewidth=1.5)
            panel_lines.append((name, line))
        axis.legend(loc="upper right", ncol=len(series), fontsize="small")
        lines.append(panel_lines)
    axes[2].secondary_yaxis("right", functions=(
        lambda rpm: rpm * (2 * math.pi / 60),
        lambda radians: radians * (60 / (2 * math.pi)),
    )).set_ylabel("rad/s")
    axes[-1].set_xlabel("Time since first received sample (s)")
    return figure, axes, lines


def redraw(figure, axes, lines, points, window=None):
    if not points:
        return
    last_t = points[-1]["t"]
    first_t = max(points[0]["t"], last_t - window) if window else points[0]["t"]
    visible = [point for point in points if point["t"] >= first_t]
    times = [point["t"] for point in visible]
    for axis, panel_lines in zip(axes, lines):
        for name, line in panel_lines:
            line.set_data(times, [point[name] for point in visible])
        axis.relim()
        axis.autoscale_view(scalex=False, scaley=True)
        axis.set_xlim(first_t, max(first_t + 1.0, last_t))
    figure.canvas.draw_idle()


def plot_file(path, output, show, window):
    log = FocLog()
    with path.open(encoding="utf-8", errors="replace") as source:
        for line in source:
            log.add(line)
    if not log.points:
        raise SystemExit(f"No FOC log rows found in {path}")
    figure, axes, lines = make_figure()
    redraw(figure, axes, lines, list(log.points), window)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=150)
    print(f"Saved {output} ({len(log.points)} samples)")
    if show:
        plt.show()


def plot_serial(port, raw_log, output, window):
    try:
        import serial
    except ImportError:
        raise SystemExit("pyserial is required: python3 -m pip install pyserial")
    log = FocLog()
    figure, axes, lines = make_figure()
    plt.ion()
    plt.show(block=False)
    raw_log.parent.mkdir(parents=True, exist_ok=True)
    print(f"Reading {port}; saving raw log to {raw_log}")
    connection = None
    next_open = 0.0
    next_draw = 0.0
    with raw_log.open("w", encoding="utf-8", buffering=1) as saved:
        try:
            while plt.fignum_exists(figure.number):
                now = time.monotonic()
                if connection is None and now >= next_open:
                    try:
                        connection = serial.Serial(port, 115200, timeout=0)
                        pending = bytearray()
                        print(f"Connected to {port}")
                    except (OSError, serial.SerialException):
                        next_open = now + 1.0
                if connection is not None:
                    try:
                        pending.extend(connection.read(connection.in_waiting or 1))
                        while b"\n" in pending:
                            row, _, pending = pending.partition(b"\n")
                            line = (row + b"\n").decode("utf-8", errors="replace")
                            saved.write(line)
                            log.add(line)
                    except (OSError, serial.SerialException):
                        connection.close()
                        connection = None
                        next_open = now + 1.0
                        print(f"Disconnected from {port}; waiting for reconnect")
                if now >= next_draw:
                    redraw(figure, axes, lines, list(log.points), window)
                    next_draw = now + 0.25
                plt.pause(0.02)
        except KeyboardInterrupt:
            pass
        finally:
            if connection is not None:
                connection.close()
    if log.points:
        redraw(figure, axes, lines, list(log.points), window=None)
        figure.savefig(output, dpi=150)
        print(f"Saved {output} ({len(log.points)} samples)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path,
                        help="saved tio/firmware text log; omit for live serial")
    parser.add_argument("--port", default="/dev/ttyACM0",
                        help="live serial port (default: /dev/ttyACM0)")
    parser.add_argument("--save", type=Path,
                        help="raw text destination in live mode")
    parser.add_argument("--output", type=Path,
                        help="PNG destination")
    parser.add_argument("--window", type=float,
                        help="visible seconds; 0 shows all (live default: 60)")
    parser.add_argument("--no-show", action="store_true",
                        help="write PNG without opening a window (saved logs only)")
    args = parser.parse_args()
    if args.window is not None and args.window < 0:
        parser.error("--window must be nonnegative")
    if args.log is not None:
        if args.save is not None:
            parser.error("--save is only for live serial")
        output = args.output or args.log.with_suffix(".png")
        plot_file(args.log, output, not args.no_show, args.window or None)
    else:
        if args.no_show:
            parser.error("--no-show is only for saved logs")
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        raw_log = args.save or Path(__file__).resolve().parent / "logs" / f"foc_{stamp}.log"
        output = args.output or raw_log.with_suffix(".png")
        window = 60.0 if args.window is None else args.window or None
        plot_serial(args.port, raw_log, output, window)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Record Hall calibration USB CDC lines and estimate electrical offset."""

import argparse
import json
import math
import os
import select
import sys
import termios
import time
import tty
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

def circular_mean(values):
    radians = [math.radians(value) for value in values]
    x = sum(math.cos(value) for value in radians)
    y = sum(math.sin(value) for value in radians)
    return math.degrees(math.atan2(y, x)) % 360.0


def angular_distance(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def summarize(lines):
    forward = defaultdict(list)
    reverse = defaultdict(list)
    transitions = defaultdict(Counter)
    for line in lines:
        fields = line.split(",")
        if len(fields) != 10 or fields[0] != "EDGE":
            continue
        try:
            direction = fields[1]
            angle = int(fields[3]) / 1000.0
            from_state = int(fields[4])
            to_state = int(fields[5])
        except ValueError:
            continue
        if direction == "F":
            forward[(from_state, to_state)].append(angle)
            transitions[from_state][to_state] += 1
        elif direction == "R":
            # Reverse B->A crosses the same boundary as forward A->B.
            reverse[(to_state, from_state)].append(angle)

    order = [1]
    for _ in range(5):
        candidates = transitions[order[-1]]
        if not candidates:
            raise ValueError("cannot determine six-state forward Hall sequence")
        next_state = candidates.most_common(1)[0][0]
        if next_state in order or next_state not in range(1, 7):
            raise ValueError("forward Hall sequence is not a six-state cycle")
        order.append(next_state)
    if not transitions[order[-1]] or transitions[order[-1]].most_common(1)[0][0] != 1:
        raise ValueError("forward Hall sequence does not return to state 1")

    boundaries = []
    offsets = []
    for index, state in enumerate(order):
        expected = index * 60
        pair = (order[index - 1], state)
        f = forward[pair]
        r = reverse[pair]
        row = {"hall_state_after_forward_edge": state,
               "expected_boundary_deg": expected,
               "forward_edges": len(f), "reverse_edges": len(r)}
        if f and r:
            f_angle = circular_mean(f)
            r_angle = circular_mean(r)
            boundary = circular_mean([f_angle, r_angle])
            offset = (boundary - expected) % 360.0
            row.update(forward_mean_deg=f_angle, reverse_mean_deg=r_angle,
                       direction_difference_deg=angular_distance(f_angle, r_angle),
                       boundary_deg=boundary, offset_deg=offset)
            offsets.append(offset)
        boundaries.append(row)
    if len(offsets) < 6:
        raise ValueError("six Hall boundaries were not captured in both directions")
    offset = circular_mean(offsets)
    spread = max(angular_distance(value, offset) for value in offsets)
    return {"offset_deg": offset,
            "offset_u16": round(offset / 360.0 * 65536.0) % 65536,
            "max_boundary_deviation_deg": spread,
            "hall_order_for_positive_command_angle": order,
            "boundaries": boundaries,
            "note": "Commanded stator-field angle. Verify against rotor/phase wiring before FOC."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="/dev/ttyACM0")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--listen", action="store_true",
                        help="record an already-running calibration without sending S")
    parser.add_argument("--timeout", type=float, default=330.0,
                        help="seconds before sending X (default: 330 for ten turns each way)")
    args = parser.parse_args()
    output = args.output or Path("logs") / (
        "hall_cal_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
    output.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    old_settings = termios.tcgetattr(fd)
    lines = []
    pending = b""
    finished = False
    failed = False
    try:
        tty.setraw(fd)
        with output.open("w", encoding="utf-8", newline="") as log:
            if not args.listen:
                os.write(fd, b"S\n")
            deadline = time.monotonic() + args.timeout
            while time.monotonic() < deadline:
                if not select.select([fd], [], [], 0.5)[0]:
                    continue
                try:
                    data = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                if not data:
                    continue
                pending += data
                while b"\n" in pending:
                    raw, pending = pending.split(b"\n", 1)
                    line = raw.decode("utf-8", errors="replace").rstrip("\r")
                    print(line, flush=True)
                    log.write(line + "\n")
                    log.flush()
                    lines.append(line)
                    if line.startswith("DONE,"):
                        finished = True
                        break
                    if line.startswith("FAIL,"):
                        failed = True
                        break
                if finished or failed:
                    break
            if not finished and not failed:
                os.write(fd, b"X\n")
                print("Timeout: sent X to disarm", file=sys.stderr)
    except KeyboardInterrupt:
        os.write(fd, b"X\n")
        print("Interrupted: sent X to disarm", file=sys.stderr)
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, old_settings)
        os.close(fd)
    print(f"Saved {output}")
    if not finished:
        return 1
    try:
        result = summarize(lines)
    except ValueError as exc:
        print(f"No valid offset estimate: {exc}", file=sys.stderr)
        return 2
    summary_path = output.with_suffix(".summary.json")
    summary_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Offset: {result['offset_deg']:.2f} electrical degrees "
          f"(u16={result['offset_u16']}); saved {summary_path}")
    if result["max_boundary_deviation_deg"] > 10.0:
        print("Warning: Hall boundaries disagree by more than 10 degrees; "
              "do not use this offset without inspecting the log.", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

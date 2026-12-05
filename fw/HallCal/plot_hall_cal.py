#!/usr/bin/env python3
"""Plot one Hall calibration USB log as a standalone PNG."""

import argparse
import csv
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


BG = "#101827"
PANEL = "#182337"
GRID = "#344158"
TEXT = "#e6edf7"
MUTED = "#a5b4c9"
CYAN = "#42d5e8"
ORANGE = "#ffad5a"
GREEN = "#80df9d"
PINK = "#f67cae"
PURPLE = "#c6a3fa"


def read_log(path):
    states, status, edges, ending = [], [], [], None
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.reader(stream):
            if not row:
                continue
            try:
                if row[0] == "STATE" and len(row) >= 3:
                    states.append((row[1], int(row[2])))
                elif row[0] == "STATUS" and len(row) >= 13:
                    status.append({"ms": int(row[1]), "state": int(row[2]),
                                   "vbus": int(row[3]) / 1000,
                                   "iu": int(row[4]) / 1000,
                                   "iv": int(row[5]) / 1000,
                                   "iw": int(row[6]) / 1000,
                                   "id": int(row[7]) / 1000,
                                   "iq": int(row[8]) / 1000,
                                   "hall_edges": int(row[9])})
                elif row[0] == "EDGE" and len(row) >= 10:
                    edges.append({"direction": row[1], "us": int(row[2]),
                                  "angle": int(row[3]) / 1000,
                                  "from": int(row[4]), "to": int(row[5])})
                elif row[0] in ("DONE", "FAIL") and len(row) >= 5:
                    ending = (row[0], int(row[1]), int(row[2]),
                              int(row[3]), int(row[4]))
            except ValueError:
                continue
    if not states or not status:
        raise ValueError("log needs STATE and STATUS records")
    return states, status, edges, ending


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/" + name, size)


def plot(input_path, output_path):
    states, status, edges, ending = read_log(input_path)
    origin = states[0][1]
    for point in status:
        point["t"] = (point["ms"] - origin) / 1000
    for point in edges:
        point["t"] = point["us"] / 1_000_000 - origin / 1000
    stage = [(name, (ms - origin) / 1000) for name, ms in states]
    duration = max(status[-1]["t"], edges[-1]["t"] if edges else 0,
                   (ending[2] - origin) / 1000 if ending else 0)
    xmax = max(5.0, int(duration + 2.99) // 5 * 5 + 5)

    width, height = 1920, 1710
    image = Image.new("RGB", (width, height), BG)
    draw = ImageDraw.Draw(image)
    draw.text((96, 48), "Hall angle calibration", font=font(46, True), fill=TEXT)
    draw.text((97, 112), input_path.name, font=font(23), fill=MUTED)
    f_count = sum(e["direction"] == "F" for e in edges)
    r_count = sum(e["direction"] == "R" for e in edges)
    result = (f"{ending[0]} {ending[1]}" if ending else "incomplete log")
    draw.text((96, 160),
              f"{result}    |    forward {f_count} edges    reverse {r_count} edges"
              f"    |    {duration:.1f} s", font=font(25, True),
              fill=GREEN if ending and ending[0] == "DONE" else ORANGE)

    left, right = 150, 1850
    panels = [(310, 540), (630, 860), (950, 1180), (1270, 1500)]
    names = ["d/q current", "Measured phase currents",
             "Command angle at Hall transitions", "Hall state after each transition"]
    limits = [(-0.4, 1.8), (-1.6, 1.6), (0, 360), (0.5, 6.5)]

    def px(t):
        return left + (right - left) * t / xmax

    def py(value, panel):
        top, bottom = panels[panel]
        low, high = limits[panel]
        return bottom - (bottom - top) * (value - low) / (high - low)

    def series(points, panel, color, width_px=3):
        coords = [(px(t), py(y, panel)) for t, y in points]
        if len(coords) >= 2:
            draw.line(coords, fill=color, width=width_px, joint="curve")

    draw.rounded_rectangle((90, 232, 1880, 1560), radius=20, fill=PANEL)
    for index, (top, bottom) in enumerate(panels):
        draw.text((left, top - 59), names[index], font=font(27, True), fill=TEXT)
        ticks = ([0, 0.5, 1, 1.5] if index == 0 else
                 [-1.5, -1, 0, 1, 1.5] if index == 1 else
                 [0, 90, 180, 270, 360] if index == 2 else [1, 2, 3, 4, 5, 6])
        for value in ticks:
            y = py(value, index)
            draw.line((left, y, right, y), fill=GRID, width=1)
            draw.text((left - 88, y - 12), f"{value:g}", font=font(19), fill=MUTED)
        tick_step = 30 if xmax > 120 else 5
        for t in range(0, int(xmax) + 1, tick_step):
            x = px(t)
            draw.line((x, top, x, bottom), fill=GRID, width=1)
            draw.text((x - 15, bottom + 10), str(t), font=font(18), fill=MUTED)
        draw.text((right - 76, bottom + 10), "s", font=font(18), fill=MUTED)
        for label, t in stage[1:]:
            x = px(t)
            draw.line((x, top, x, bottom), fill=PURPLE, width=2)
            if index == 0:
                label_y = top + (38 if label == "HOLD" else 8)
                draw.text((x + 6, label_y), label, font=font(17), fill=PURPLE)

    # During ALIGN the target ramps to 1.5 A, then stays there.
    series([(0, 0), (0.5, 1.5), (duration, 1.5)], 0, MUTED, 2)
    series([(p["t"], p["id"]) for p in status], 0, CYAN)
    series([(p["t"], p["iq"]) for p in status], 0, ORANGE)
    draw.text((1330, 264), "Id measured", font=font(19), fill=CYAN)
    draw.text((1490, 264), "Iq measured", font=font(19), fill=ORANGE)
    draw.text((1650, 264), "Id target", font=font(19), fill=MUTED)

    for name, color in (("iu", CYAN), ("iv", ORANGE), ("iw", PINK)):
        series([(p["t"], p[name]) for p in status], 1, color, 3)
    draw.text((1550, 579), "U", font=font(20), fill=CYAN)
    draw.text((1610, 579), "V", font=font(20), fill=ORANGE)
    draw.text((1670, 579), "W", font=font(20), fill=PINK)

    for direction, color in (("F", CYAN), ("R", ORANGE)):
        subset = [e for e in edges if e["direction"] == direction]
        for e in subset:
            x, y = px(e["t"]), py(e["angle"], 2)
            draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=color)
    draw.text((1410, 894), "Forward", font=font(19), fill=CYAN)
    draw.text((1550, 894), "Reverse", font=font(19), fill=ORANGE)

    for direction, color in (("F", CYAN), ("R", ORANGE)):
        subset = [e for e in edges if e["direction"] == direction]
        for e in subset:
            x, y = px(e["t"]), py(e["to"], 3)
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill=color)
    if ending and ending[0] == "FAIL" and ending[1] == 6:
        draw.text((110, 1600),
                  "Reverse sweep ended with too few Hall edges; offset is not valid.",
                  font=font(24, True), fill=ORANGE)
    else:
        draw.text((110, 1600),
                  "Check forward and reverse boundaries before using the offset.",
                  font=font(22), fill=MUTED)
    draw.text((110, 1640),
              "State bands: ALIGN / FORWARD / HOLD / REVERSE. "
              "Purple lines mark stage changes.", font=font(19), fill=MUTED)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    image.save(output_path)
    return output_path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = plot(args.log, args.output or args.log.with_suffix(".png"))
    print(result)

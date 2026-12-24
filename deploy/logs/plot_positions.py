#!/usr/bin/env python3
"""Plot the measured and commanded joint angles in a HORA deployment CSV."""

import argparse
import csv
import json
from math import isfinite
from pathlib import Path
import sys

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from hongkong_deploy.joints import JOINT_NAMES


def parse_angles(cell):
    values = json.loads(cell)
    if not isinstance(values, list) or len(values) != len(JOINT_NAMES):
        raise ValueError(f"expected {len(JOINT_NAMES)} joint angles")
    angles = tuple(float(value) for value in values)
    if not all(map(isfinite, angles)):
        raise ValueError("joint angles must be finite")
    return angles


def read_positions(path):
    times, feedback, commands = [], [], []
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        columns = {"time_s", "joint_feedback_rad", "joint_command_rad"}
        if not columns.issubset(reader.fieldnames or []):
            raise ValueError("expected time_s, joint_feedback_rad and joint_command_rad columns")
        for row in reader:
            try:
                time = float(row["time_s"])
                if not isfinite(time) or (times and time <= times[-1]):
                    raise ValueError("timestamps must be finite and strictly increasing")
                measured = parse_angles(row["joint_feedback_rad"])
                target = parse_angles(row["joint_command_rad"])
            except (ValueError, TypeError) as exc:
                raise ValueError(f"line {reader.line_num}: {exc}") from exc
            times.append(time)
            feedback.append(measured)
            commands.append(target)
    if not times:
        raise ValueError("no policy samples in CSV")
    return times, list(zip(*feedback)), list(zip(*commands))


def plot_positions(path):
    times, feedback, commands = read_positions(path)
    fig = Figure(figsize=(14, 12), dpi=160)
    FigureCanvasAgg(fig)
    axes = fig.subplots(5, 4, sharex=True)
    single_sample = len(times) == 1
    fingers = (range(0, 5), range(5, 9), range(9, 13), range(13, 17))
    for column, motors in enumerate(fingers):
        for row, motor in enumerate(motors):
            ax = axes[row, column]
            joint = JOINT_NAMES[motor][:-len("_joint")].replace("_", " ")
            ax.plot(times, feedback[motor], color="#146997", linewidth=1.6,
                    marker="o" if single_sample else None, label="Feedback")
            ax.step(times, commands[motor], where="post", color="#bc4d15", linestyle="--",
                    linewidth=1.4, marker="x" if single_sample else None, label="Command")
            ax.set_title(f"{motor:02d}  {joint}", fontsize=10)
            ax.grid(alpha=.25)
            ax.tick_params(labelsize=8, labelbottom=row == len(motors) - 1)
        for row in range(len(motors), axes.shape[0]):
            axes[row, column].set_axis_off()

    fig.suptitle(path.stem, fontsize=15, y=.98)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(.5, .955), ncol=2, frameon=False)
    fig.supxlabel("Time (s)", y=.025)
    fig.supylabel("Joint position (rad)", x=.025)
    fig.subplots_adjust(left=.09, right=.98, bottom=.08, top=.89, hspace=.52, wspace=.31)
    output = path.with_suffix(".png")
    fig.savefig(output)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path, help="input CSV; writes a same-stem PNG beside it")
    args = parser.parse_args()
    if args.csv_path.suffix.lower() != ".csv":
        parser.error("input must be a .csv file")
    try:
        output = plot_positions(args.csv_path)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{args.csv_path}: {exc}\n")
    print(output)


if __name__ == "__main__":
    main()

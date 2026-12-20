"""Plot the generated evidence; requires Matplotlib only for this command."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def read_trace(path):
    with path.open(newline="", encoding="utf-8") as handle:
        return [{key: value if key == "case" else float(value)
                 for key, value in row.items()} for row in csv.DictReader(handle)]


def plot_evidence(evidence, output):
    tracking = read_trace(evidence / "tracking.csv")
    saturation = read_trace(evidence / "saturation.csv")
    t = [row["time_s"] for row in tracking]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    navy, orange, slate = "#17547c", "#bd4d28", "#666c75"
    speed, current, voltage, recovery = axes.flat
    speed.plot(t, [row["reference_rad_s"] for row in tracking], "--", color=slate, label="Reference")
    speed.plot(t, [row["speed_rad_s"] for row in tracking], color=navy, label="Measured speed (model)")
    speed.set(ylabel="Angular speed (rad/s)", title="Speed tracking and load rejection")
    speed.legend(loc="lower right", fontsize=8)
    current.plot(t, [row["current_a"] for row in tracking], color=navy)
    current.set(ylabel="Armature current (A)", title="Armature current at controller samples")
    voltage.plot(t, [row["voltage_v"] for row in tracking], color=navy)
    voltage.axhline(12, linestyle="--", color=slate, linewidth=1)
    voltage.axhline(-12, linestyle="--", color=slate, linewidth=1)
    voltage.set(ylabel="Applied voltage (V)", title="Voltage-limited drive")
    for axis in (speed, current, voltage):
        axis.axvspan(0.9, 1.5, alpha=0.13, color=orange)
    speed.text(1.2, 18, "0.06 N·m load", ha="center", color=orange, fontsize=8)
    for label, color in (("antiwindup", navy), ("no_antiwindup", orange)):
        rows = [row for row in saturation if row["case"] == label]
        recovery.plot([row["time_s"] for row in rows], [row["speed_rad_s"] for row in rows],
                      label=label.replace("_", " "), color=color)
    rows = [row for row in saturation if row["case"] == "antiwindup"]
    recovery.plot([row["time_s"] for row in rows], [row["reference_rad_s"] for row in rows],
                  "--", color=slate, label="Reference")
    recovery.axvline(0.7, color=slate, linewidth=1, linestyle=":")
    recovery.set(ylabel="Angular speed (rad/s)", title="Recovery from an unreachable setpoint")
    recovery.legend(fontsize=8, loc="upper right")
    for axis in axes.flat:
        axis.set_xlabel("Time (s)")
        axis.grid(alpha=0.25)
        axis.spines[["right", "top"]].set_visible(False)
    fig.suptitle("Sampled-data DC motor speed control | numerical simulation", fontsize=15)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, default=Path("evidence"))
    parser.add_argument("--out", type=Path, default=Path("docs/response.png"))
    args = parser.parse_args()
    plot_evidence(args.evidence, args.out)


if __name__ == "__main__":
    main()

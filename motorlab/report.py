"""Generate deterministic engineering evidence and exit nonzero on failure."""
import argparse
import csv
from dataclasses import asdict, replace
import json
from pathlib import Path

from motorlab.model import Motor, design_pi
from motorlab.simulation import (parameter_corners, saturation_profile, settling_time,
                                 simulate, tracking_metrics, tracking_profile)


LIMITS = {
    "step_settle_s": 0.35,
    "step_overshoot_pct": 15.0,
    "load_max_deviation_pct": 8.0,
    "load_recover_s": 0.20,
    "unload_max_deviation_pct": 8.0,
    "unload_recover_s": 0.20,
    "final_error_pct": 1.0,
}


def passed(metrics, supply_v):
    return (all(metrics[key] is not None and metrics[key] <= limit
                for key, limit in LIMITS.items()) and
            metrics["peak_voltage_v"] <= supply_v + 1e-10)


def rounded(value):
    if isinstance(value, float):
        return float(f"{value:.9g}")
    return value


def rounded_record(record):
    return {key: rounded(value) for key, value in record.items()}


def write_csv(path, records):
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rounded_record(row) for row in records)


def run_report(output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    gains = design_pi(Motor())
    nominal = simulate(tracking_profile, gains=gains)
    metrics = tracking_metrics(nominal)
    corners = []
    for scales, motor, supply in parameter_corners():
        outcome = tracking_metrics(simulate(tracking_profile, motor=motor,
                                            gains=gains, supply_v=supply))
        corners.append(dict(zip(("R_scale", "L_scale", "J_scale", "K_scale", "b_scale", "supply_scale"), scales)) |
                       outcome | {"pass": passed(outcome, supply)})

    saturation = []
    saturation_metrics = {}
    for label, case_gains in (("antiwindup", gains), ("no_antiwindup", replace(gains, kaw=0))):
        rows = simulate(saturation_profile, gains=case_gains, duration_s=1.6)
        saturation.extend({"case": label} | asdict(row) for row in rows)
        saturation_metrics[label] = {"recovery_s": settling_time(rows, 0.7, 1.6, 110.0, 2.2),
                                     "peak_abs_integrator_v": max(abs(row.integrator_v) for row in rows)}
    controlled = saturation_metrics["antiwindup"]
    unprotected = saturation_metrics["no_antiwindup"]
    recovery = controlled["recovery_s"]
    other = unprotected["recovery_s"]
    antiwindup_pass = (recovery is not None and recovery <= 0.30 and
                       (other is None or recovery < other) and
                       controlled["peak_abs_integrator_v"] < unprotected["peak_abs_integrator_v"])

    write_csv(output / "tracking.csv", [asdict(row) for row in nominal])
    write_csv(output / "corners.csv", corners)
    write_csv(output / "saturation.csv", saturation)
    summary = {
        "motor": asdict(Motor()),
        "gains": rounded_record(asdict(gains)),
        "control_period_s": 0.001,
        "plant_step_s": 0.00025,
        "limits": LIMITS,
        "nominal": rounded_record(metrics) | {"pass": passed(metrics, 12.0)},
        "corners": {"tested": len(corners), "passed": sum(row["pass"] for row in corners),
                    "worst_case_peaks": rounded_record({key: max(row[key] for row in corners
                                                                  if row[key] is not None)
                                                        if any(row[key] is not None for row in corners)
                                                        else None for key in metrics})},
        "saturation": {label: rounded_record(result) for label, result in saturation_metrics.items()} |
                      {"pass": antiwindup_pass},
    }
    summary["pass"] = summary["nominal"]["pass"] and all(row["pass"] for row in corners) and antiwindup_pass
    (output / "metrics.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                                         encoding="utf-8", newline="\n")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("evidence"))
    args = parser.parse_args()
    summary = run_report(args.out)
    print(json.dumps(summary, indent=2, allow_nan=False))
    raise SystemExit(0 if summary["pass"] else 1)


if __name__ == "__main__":
    main()

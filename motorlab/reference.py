"""Independent exact held-input plant reference for the RK4 simulation."""

import argparse
import json
from math import cos, cosh, exp, isfinite, sin, sinh, sqrt
from pathlib import Path

from motorlab.model import Motor, design_pi
from motorlab.simulation import parameter_corners, simulate, tracking_profile

PERIOD_S = 0.001
MAX_CURRENT_ERROR_A = 0.001
MAX_SPEED_ERROR_RAD_S = 0.001


def transition_matrix(motor, dt):
    """Real 2x2 matrix exponential exp(A*dt) for the electrical/mechanical states."""
    if not isfinite(dt) or dt < 0:
        raise ValueError("Reference step must be finite and nonnegative.")
    a = -motor.resistance_ohm / motor.inductance_h
    b = -motor.back_emf_v_per_rad_s / motor.inductance_h
    c = motor.torque_nm_per_a / motor.inertia_kg_m2
    d = -motor.damping_nm_per_rad_s / motor.inertia_kg_m2
    half_trace = (a + d) / 2
    half_difference = (a - d) / 2
    discriminant = half_difference**2 + b * c
    if discriminant > 0:
        rate = sqrt(discriminant)
        if rate * dt < 1e-6:
            scale = exp(half_trace * dt)
            diagonal = scale * cosh(rate * dt)
            off_diagonal = scale * sinh(rate * dt) / rate
        else:
            # Combine the decaying eigenvalue exponentials directly rather
            # than multiplying an exponentially large cosh by a small exp.
            slow = exp((half_trace + rate) * dt)
            fast = exp((half_trace - rate) * dt)
            diagonal = (slow + fast) / 2
            off_diagonal = (slow - fast) / (2 * rate)
    elif discriminant < 0:
        rate = sqrt(-discriminant)
        scale = exp(half_trace * dt)
        diagonal = scale * cos(rate * dt)
        off_diagonal = scale * sin(rate * dt) / rate
    else:
        diagonal = exp(half_trace * dt)
        off_diagonal = dt * diagonal
    return ((diagonal + half_difference * off_diagonal, b * off_diagonal),
            (c * off_diagonal, diagonal - half_difference * off_diagonal))


def held_step(motor, matrix, current, speed, voltage, load):
    """Independent equilibrium shift plus exact state transition."""
    determinant = (motor.resistance_ohm * motor.damping_nm_per_rad_s +
                   motor.torque_nm_per_a * motor.back_emf_v_per_rad_s)
    steady_current = (motor.damping_nm_per_rad_s * voltage +
                      motor.back_emf_v_per_rad_s * load) / determinant
    steady_speed = (motor.torque_nm_per_a * voltage -
                    motor.resistance_ohm * load) / determinant
    di, dw = current - steady_current, speed - steady_speed
    (m00, m01), (m10, m11) = matrix
    return steady_current + m00 * di + m01 * dw, steady_speed + m10 * di + m11 * dw


def replay_errors(rows, motor, period_s):
    """Replay the exact same voltage/load holds, comparing at controller sample times."""
    matrix = transition_matrix(motor, period_s)
    current = speed = 0.0
    current_error = speed_error = 0.0
    for row in rows:
        current_error = max(current_error, abs(current - row.current_a))
        speed_error = max(speed_error, abs(speed - row.speed_rad_s))
        current, speed = held_step(motor, matrix, current, speed, row.voltage_v, row.load_nm)
        if not all(isfinite(value) for value in (current, speed)):
            raise ValueError("Reference plant state became non-finite.")
    return {"max_current_error_A": current_error, "max_speed_error_rad_s": speed_error,
            "pass": current_error <= MAX_CURRENT_ERROR_A and speed_error <= MAX_SPEED_ERROR_RAD_S}


def build_report():
    nominal = Motor()
    gains = design_pi(nominal)
    nominal_result = replay_errors(simulate(tracking_profile, motor=nominal, gains=gains),
                                   nominal, PERIOD_S)
    corners = []
    for scales, motor, supply in parameter_corners():
        rows = simulate(tracking_profile, motor=motor, gains=gains, supply_v=supply)
        result = replay_errors(rows, motor, PERIOD_S)
        corners.append({"scales": list(scales), **result})
    return {
        "reference_period_s": PERIOD_S,
        "current_error_limit_A": MAX_CURRENT_ERROR_A,
        "speed_error_limit_rad_s": MAX_SPEED_ERROR_RAD_S,
        "nominal": nominal_result,
        "corner_count": len(corners),
        "corner_passed": sum(row["pass"] for row in corners),
        "worst_current_error": max(corners, key=lambda row: row["max_current_error_A"]),
        "worst_speed_error": max(corners, key=lambda row: row["max_speed_error_rad_s"]),
        "corners": corners,
        "pass": nominal_result["pass"] and all(row["pass"] for row in corners),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("evidence/reference_comparison.json"))
    args = parser.parse_args()
    result = build_report()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n",
                        encoding="utf-8", newline="\n")
    print(f"Exact replay: nominal {'PASS' if result['nominal']['pass'] else 'FAIL'}, "
          f"{result['corner_passed']}/{result['corner_count']} corners")
    print(f"Worst absolute errors: {result['worst_current_error']['max_current_error_A']:.6g} A, "
          f"{result['worst_speed_error']['max_speed_error_rad_s']:.6g} rad/s")
    raise SystemExit(0 if result["pass"] else 1)


if __name__ == "__main__":
    main()

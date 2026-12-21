"""Independent fixed-point oracle and board ROM generator for the nominal PI.

The original floating-point plant/controller is unchanged. Its measured-speed
traces are replayed (open-loop replay, not a fixed-point closed-loop simulation).
"""
import argparse
import random
from pathlib import Path
from motorlab.model import Motor, SpeedPI, design_pi
from motorlab.simulation import simulate, tracking_profile, saturation_profile

N = 4096
F = 16
C = 20
SPEED_BITS = 26
VOLT_BITS = 28
S = 1 << F
VMAX = 12 * S
VMIN_STATE = -(1 << (VOLT_BITS-1))
VMAX_STATE = (1 << (VOLT_BITS-1))-1


def clip(value, lo, hi):
    return max(lo, min(hi, value))


def quantize_speed(value):
    q = round(value * S)
    if not -(1 << (SPEED_BITS-1)) <= q < (1 << (SPEED_BITS-1)):
        raise ValueError("Speed outside Q16 input range")
    return q


def coefficient_values():
    g = design_pi(Motor())
    return tuple(round(v * (1 << C)) for v in (g.kp, 0.001*g.ki, 0.001*g.kaw))


def product_rounded(value, coefficient):
    # Exact Python integer arithmetic, nearest quantum; half ties toward +infinity.
    return (value * coefficient + (1 << (C-1))) // (1 << C)


def step(reference, measured, integral):
    kp, ki_t, kaw_t = coefficient_values()
    error = reference - measured
    raw = integral + product_rounded(error, kp)
    voltage = clip(raw, -VMAX, VMAX)
    integral = clip(integral + product_rounded(error, ki_t) +
                    product_rounded(voltage-raw, kaw_t), VMIN_STATE, VMAX_STATE)
    return voltage, integral


def word(reset, ref, measured, voltage, integral):
    value = 1  # Valid marker on EVERY word detects an unloaded all-zero ROM.
    for field, bits in ((reset, 1), (ref, SPEED_BITS), (measured, SPEED_BITS),
                        (voltage, VOLT_BITS), (integral, VOLT_BITS)):
        value = (value << bits) | (field & ((1 << bits)-1))
    return f"{value:028x}"


def generate():
    words = []
    max_voltage_error = 0.0
    max_integral_error = 0.0
    saturated_positive = saturated_negative = 0
    g = design_pi(Motor())
    segments = [
        [(quantize_speed(r.reference_rad_s), quantize_speed(r.speed_rad_s))
         for r in simulate(tracking_profile, duration_s=2.2)],
        [(quantize_speed(r.reference_rad_s), quantize_speed(r.speed_rad_s))
         for r in simulate(saturation_profile, duration_s=1.6)],
    ]
    # Independent signed extremes, sign reversals, repeatable random inputs.
    lo, hi = -(1 << 25), (1 << 25)-1
    directed = [(lo, hi), (hi, lo), (hi, hi), (lo, lo), (0, 0), (1, 0), (-1, 0)]
    rng = random.Random(604)
    directed += [(rng.randint(lo, hi), rng.randint(lo, hi))
                 for _ in range(N-sum(map(len, segments))-len(directed))]
    segments.append(directed)
    for segment in segments:
        integral = 0
        reference_pi = SpeedPI(g, 12.0, 0.001)
        for i, (ref, measured) in enumerate(segment):
            voltage, integral = step(ref, measured, integral)
            float_voltage, _ = reference_pi.update(ref / S, measured / S)
            max_voltage_error = max(max_voltage_error, abs(voltage / S - float_voltage))
            max_integral_error = max(max_integral_error, abs(integral / S - reference_pi.integral_v))
            saturated_positive += voltage == VMAX
            saturated_negative += voltage == -VMAX
            words.append(word(i == 0, ref, measured, voltage, integral))
    if len(words) != N or not saturated_positive or not saturated_negative:
        raise AssertionError("BIST coverage incomplete")
    # Quantized samples replay the original nominal PI as an independent float oracle.
    if max_voltage_error > 0.02 or max_integral_error > 0.02:
        raise AssertionError(f"Fixed-point error exceeds 20 mV: {max_voltage_error}, {max_integral_error}")
    summary = (f"{N} samples, {saturated_positive} positive and {saturated_negative} negative saturated, "
               f"max replay voltage error {max_voltage_error:.6f} V, "
               f"max integrator error {max_integral_error:.6f} V")
    return "\n".join(words) + "\n", summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=Path("build/basys3/pi_bist.mem"))
    args = parser.parse_args()
    data, summary = generate()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(data, encoding="ascii", newline="\n")
    print(summary)


if __name__ == "__main__":
    main()

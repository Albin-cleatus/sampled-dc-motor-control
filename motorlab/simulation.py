"""Repeatable sampled-data experiments and objective measurements."""
from dataclasses import dataclass, replace
from itertools import product
from math import isfinite

from motorlab.model import Motor, SpeedPI, design_pi


@dataclass(frozen=True)
class Sample:
    time_s: float
    reference_rad_s: float
    load_nm: float
    speed_rad_s: float
    current_a: float
    voltage_v: float
    raw_voltage_v: float
    integrator_v: float
    interval_peak_abs_current_a: float


def simulate(profile, motor=None, gains=None, supply_v=12.0, duration_s=2.2,
             period_s=0.001, plant_substeps=4):
    """Sample speed, update PI, and hold the voltage over each plant interval.

    Row k records the state at t=kT, the command held over [t,t+T), and
    the integrator immediately after its discrete update. The interval peak
    includes the starting current and every plant integration substep. The final row is
    the start of the final held interval, not a duplicate terminal sample.
    """
    motor = motor if motor is not None else Motor()
    gains = gains if gains is not None else design_pi(motor)
    if not isfinite(duration_s) or duration_s <= 0:
        raise ValueError("Duration must be finite and positive.")
    if not isinstance(plant_substeps, int) or plant_substeps < 1:
        raise ValueError("Plant substeps must be a positive integer.")
    controller = SpeedPI(gains, supply_v, period_s)
    steps = round(duration_s / period_s)
    if steps < 1 or abs(steps * period_s - duration_s) > 1e-10:
        raise ValueError("Duration must contain a whole number of control periods.")
    current, speed = 0.0, 0.0
    dt = period_s / plant_substeps
    rows = []
    for index in range(steps):
        time = index * period_s
        reference, load = profile(time)
        if not all(isfinite(v) for v in (reference, load)):
            raise ValueError("Profile values must be finite.")
        voltage, raw = controller.update(reference, speed)
        start_current, start_speed = current, speed
        interval_peak = abs(current)
        for _ in range(plant_substeps):
            current, speed = motor.advance(current, speed, voltage, load, dt)
            interval_peak = max(interval_peak, abs(current))
        if not all(isfinite(v) for v in (current, speed, controller.integral_v)):
            raise ValueError("Numerical integration became non-finite.")
        rows.append(Sample(time, reference, load, start_speed, start_current, voltage, raw,
                           controller.integral_v, interval_peak))
    return rows


def tracking_profile(time):
    reference = 110.0 if time >= 0.1 else 0.0
    load = 0.06 if 0.9 <= time < 1.5 else 0.0
    return reference, load


def saturation_profile(time):
    reference = 0.0 if time < 0.1 else 300.0 if time < 0.7 else 110.0
    return reference, 0.0


def window(rows, start, end):
    return [row for row in rows if start <= row.time_s < end]


def settling_time(rows, start, end, target, tolerance):
    """Elapsed time until all remaining samples in the window are in-band."""
    segment = window(rows, start, end)
    if not segment:
        raise ValueError("Measurement window has no samples.")
    last_bad = -1
    for index, row in enumerate(segment):
        if abs(row.speed_rad_s - target) > tolerance:
            last_bad = index
    if last_bad == len(segment) - 1:
        return None
    return segment[last_bad + 1].time_s - start


def tracking_metrics(rows):
    target = 110.0
    step = window(rows, 0.1, 0.9)
    load = window(rows, 0.9, 1.5)
    unload = window(rows, 1.5, 2.2)
    return {
        "step_settle_s": settling_time(rows, 0.1, 0.9, target, target * 0.02),
        "step_overshoot_pct": max(0.0, (max(row.speed_rad_s for row in step) - target) / target * 100),
        "load_max_deviation_pct": max(abs(row.speed_rad_s - target) for row in load) / target * 100,
        "load_recover_s": settling_time(rows, 0.9, 1.5, target, target * 0.02),
        "unload_max_deviation_pct": max(abs(row.speed_rad_s - target) for row in unload) / target * 100,
        "unload_recover_s": settling_time(rows, 1.5, 2.2, target, target * 0.02),
        "final_error_pct": abs(rows[-1].speed_rad_s - target) / target * 100,
        "peak_current_a": max(row.interval_peak_abs_current_a for row in rows),
        "peak_voltage_v": max(abs(row.voltage_v) for row in rows),
    }


def parameter_corners():
    """Full factorial corners; the motor constant pair scales together in SI."""
    nominal = Motor()
    for r, inductance, inertia, k, damping, supply in product((0.8, 1.2), (0.8, 1.2), (0.7, 1.3),
                                                 (0.9, 1.1), (0.75, 1.25), (0.9, 1.1)):
        motor = replace(nominal, resistance_ohm=nominal.resistance_ohm * r,
                        inductance_h=nominal.inductance_h * inductance,
                        inertia_kg_m2=nominal.inertia_kg_m2 * inertia,
                        torque_nm_per_a=nominal.torque_nm_per_a * k,
                        back_emf_v_per_rad_s=nominal.back_emf_v_per_rad_s * k,
                        damping_nm_per_rad_s=nominal.damping_nm_per_rad_s * damping)
        yield (r, inductance, inertia, k, damping, supply), motor, 12.0 * supply

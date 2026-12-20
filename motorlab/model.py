"""SI-unit brushed DC motor, averaged ideal full bridge, and digital PI."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Motor:
    resistance_ohm: float = 1.2
    inductance_h: float = 0.003
    torque_nm_per_a: float = 0.055
    back_emf_v_per_rad_s: float = 0.055
    inertia_kg_m2: float = 0.0002
    damping_nm_per_rad_s: float = 0.0002

    def __post_init__(self):
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError("Motor parameters must be finite and positive.")

    def derivatives(self, current_a, speed_rad_s, voltage_v, load_nm):
        return ((voltage_v - self.resistance_ohm * current_a -
                 self.back_emf_v_per_rad_s * speed_rad_s) / self.inductance_h,
                (self.torque_nm_per_a * current_a - self.damping_nm_per_rad_s *
                 speed_rad_s - load_nm) / self.inertia_kg_m2)

    def equilibrium(self, voltage_v, load_nm):
        """Analytical steady state (current, angular speed)."""
        speed = (self.torque_nm_per_a * voltage_v - self.resistance_ohm * load_nm) / (
            self.resistance_ohm * self.damping_nm_per_rad_s +
            self.torque_nm_per_a * self.back_emf_v_per_rad_s)
        current = (voltage_v - self.back_emf_v_per_rad_s * speed) / self.resistance_ohm
        return current, speed

    def advance(self, current_a, speed_rad_s, voltage_v, load_nm, dt):
        """One classical fourth-order Runge–Kutta step at held input voltage/load."""
        di1, dw1 = self.derivatives(current_a, speed_rad_s, voltage_v, load_nm)
        di2, dw2 = self.derivatives(current_a + dt * di1 / 2, speed_rad_s + dt * dw1 / 2,
                                    voltage_v, load_nm)
        di3, dw3 = self.derivatives(current_a + dt * di2 / 2, speed_rad_s + dt * dw2 / 2,
                                    voltage_v, load_nm)
        di4, dw4 = self.derivatives(current_a + dt * di3, speed_rad_s + dt * dw3,
                                    voltage_v, load_nm)
        return (current_a + dt * (di1 + 2 * di2 + 2 * di3 + di4) / 6,
                speed_rad_s + dt * (dw1 + 2 * dw2 + 2 * dw3 + dw4) / 6)


@dataclass(frozen=True)
class Gains:
    kp: float
    ki: float
    kaw: float = 30.0

    def __post_init__(self):
        if not all(isfinite(value) and value >= 0 for value in vars(self).values()):
            raise ValueError("Controller gains must be finite and nonnegative.")


def design_pi(motor, natural_frequency=25.0, damping_ratio=0.9):
    """Match the denominator of the reduced electrical steady-state plant."""
    if not all(isfinite(v) and v > 0 for v in (natural_frequency, damping_ratio)):
        raise ValueError("Design frequency and damping ratio must be finite and positive.")
    a = (motor.damping_nm_per_rad_s + motor.torque_nm_per_a *
         motor.back_emf_v_per_rad_s / motor.resistance_ohm) / motor.inertia_kg_m2
    beta = motor.torque_nm_per_a / (motor.resistance_ohm * motor.inertia_kg_m2)
    return Gains(kp=(2 * damping_ratio * natural_frequency - a) / beta,
                 ki=natural_frequency**2 / beta)


class SpeedPI:
    """Discrete PI and optional voltage-tracking back-calculation antiwindup."""

    def __init__(self, gains, supply_v, period_s):
        if not all(isfinite(v) and v > 0 for v in (supply_v, period_s)):
            raise ValueError("Supply and control period must be finite and positive.")
        self.gains = gains
        self.supply_v = supply_v
        self.period_s = period_s
        self.integral_v = 0.0

    def update(self, reference_rad_s, measured_rad_s):
        if not all(isfinite(value) for value in (reference_rad_s, measured_rad_s)):
            raise ValueError("Reference and measurement must be finite.")
        error = reference_rad_s - measured_rad_s
        raw = self.gains.kp * error + self.integral_v
        if not isfinite(raw):
            raise ValueError("Controller command overflowed.")
        voltage = max(-self.supply_v, min(self.supply_v, raw))
        integral_next = self.integral_v + self.period_s * (self.gains.ki * error +
                                                          self.gains.kaw * (voltage - raw))
        if not isfinite(integral_next):
            raise ValueError("Controller integral update overflowed.")
        self.integral_v = integral_next
        return voltage, raw

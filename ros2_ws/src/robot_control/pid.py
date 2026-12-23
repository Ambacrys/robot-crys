from typing import Optional, Tuple


class PIDController:
    """Kontroler PID sederhana dengan fitur anti-windup (clamping)."""

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        output_limits: Tuple[Optional[float], Optional[float]] = (None, None),
        integral_limits: Tuple[Optional[float], Optional[float]] = (None, None),
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_output, self.max_output = output_limits
        self.min_integral, self.max_integral = integral_limits
        self._integral = 0.0
        self._prev_error = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0

    @staticmethod
    def _clamp(value: float, lower: Optional[float], upper: Optional[float]) -> float:
        if lower is not None and value < lower:
            return lower
        if upper is not None and value > upper:
            return upper
        return value

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement
        candidate_integral = self._clamp(
            self._integral + error * dt, self.min_integral, self.max_integral
        )
        derivative = (error - self._prev_error) / dt
        self._prev_error = error

        p_term = self.kp * error
        i_term = self.ki * candidate_integral
        d_term = self.kd * derivative
        raw_output = p_term + i_term + d_term
        output = self._clamp(raw_output, self.min_output, self.max_output)

        # Anti-windup: hentikan akumulasi integral jika output jenuh searah error
        saturated_high = self.max_output is not None and raw_output > self.max_output and error > 0
        saturated_low = self.min_output is not None and raw_output < self.min_output and error < 0
        if not (saturated_high or saturated_low):
            self._integral = candidate_integral

        return output

from typing import Optional


class PIDController:
    """Kontroler PID sederhana dengan fitur integral anti-windup (clamping)."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        integral_limit: Optional[float] = None,
    ) -> None:
        if integral_limit is not None and integral_limit < 0:
            raise ValueError("Nilai integral_limit tidak boleh negatif")

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.prev_error = 0.0

    def reset(self) -> None:
        """Mereset state integral dan error sebelumnya."""
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, setpoint: float, measured: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("Nilai dt harus lebih besar dari 0")

        error = setpoint - measured
        self.integral += error * dt

        # Anti-windup: batasi (clamp) akumulasi integral
        if self.integral_limit is not None:
            self.integral = max(
                -self.integral_limit, min(self.integral_limit, self.integral)
            )

        derivative = (error - self.prev_error) / dt
        self.prev_error = error

        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

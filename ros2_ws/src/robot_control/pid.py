class PIDController:
    """Kontroler PID sederhana untuk proyek robot-crys."""

    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self._integral = 0.0
        self._prev_error = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement
        self._integral += error * dt
        derivative = (error - self._prev_error) / dt
        self._prev_error = error

        p_term = self.kp * error
        i_term = self.ki * self._integral
        d_term = self.kd * derivative
        return p_term + i_term + d_term

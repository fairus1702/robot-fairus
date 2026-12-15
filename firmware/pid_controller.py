class PIDController:
    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        out_min: float = -100.0,
        out_max: float = 100.0,
        anti_windup: bool = False,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.integral = 0.0
        self.prev_error = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, setpoint: float, measured: float, dt: float) -> float:
        error = setpoint - measured
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        delta_integral = (error * dt) if dt > 0 else 0.0
        candidate_integral = self.integral + delta_integral

        raw_output = (
            (self.kp * error)
            + (self.ki * candidate_integral)
            + (self.kd * derivative)
        )

        if self.anti_windup:
            saturating_high = raw_output > self.out_max and error > 0
            saturating_low = raw_output < self.out_min and error < 0
            if not (saturating_high or saturating_low):
                self.integral = candidate_integral
        else:
            self.integral = candidate_integral

        self.prev_error = error
        output = (
            (self.kp * error)
            + (self.ki * self.integral)
            + (self.kd * derivative)
        )
        return max(self.out_min, min(self.out_max, output))

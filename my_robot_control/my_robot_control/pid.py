"""Session 3 - a discrete PID controller.          >>> YOU WRITE THIS FILE <<<

Equation (discrete time, step dt):
    P = kp * e
    I = ki * (sum of e*dt)
    D = kd * (e - e_prev) / dt
    u = P + I + D,  then clamped to output_limits

Run the tests:   cd my_robot_control && python3 -m pytest test/test_pid.py -v
Stuck?  Ask for a hint (level 1), more help (level 2), or "show me" (level 3).
"""


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, output_limits=(None, None)):
        """
        kp, ki, kd     : gains
        output_limits  : (min, max); None means "no limit" on that side
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_out, self.max_out = output_limits
        self.reset()

    def reset(self):
        """Forget the past: clear the integral and the previous error."""
        # TODO: set self.integral to 0 and self.prev_error to None
        self.integral=0.0
        self.prev_error = None
    def update(self, error, dt):
        """Return the control output u for this error and time step dt [s].

        Requirements (the tests check every one of these):
          1. dt <= 0  -> raise ValueError
          2. P term   = kp * error
          3. I term   = ki * integral, where integral accumulates error * dt
          4. D term   = kd * (error - prev_error) / dt ;  on the FIRST call
                        (prev_error is None) the D term must be 0
          5. Clamp the total output to (min_out, max_out) if they are not None
          6. ANTI-WINDUP: if the output is clamped, do NOT let the integral
             keep growing in the direction that caused the saturation
        """
        # TODO
        if dt<=0:
            raise ValueError("dt must be positive")
        
        p_term=self.kp*error
        integral_ins=self.integral+(error*dt)
        i_term=self.ki*integral_ins
        if self.prev_error is None:
            derivative = 0
        else:
            derivative = (error-self.prev_error)/dt
        d_term=self.kd*derivative
        output = p_term+i_term+d_term
        self.prev_error=error
        output_raw = output
        if self.max_out is not None and output>self.max_out:
            output = self.max_out
        if self.min_out is not None and output<self.min_out:
            output = self.min_out
        if output== output_raw:
            self.integral=integral_ins
        return output

        
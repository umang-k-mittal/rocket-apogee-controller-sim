from rocket_sim.predictor import predict_apogee_rk


class PIApogeeController:
    def __init__(self, target_apogee_m, kp, ki, bias_m=0.0, activate_frac=0.5, v_subsonic_max=320.0, prediction_period=0.1):
        
        self.bias_m = bias_m
        self.target_true = target_apogee_m     
        self.target_ctrl = target_apogee_m + bias_m  

        self.kp = kp
        self.ki = ki

        self.activate_frac = activate_frac
        self.v_subsonic_max = v_subsonic_max

        self.integral = 0.0
        self.last_t = None

        self.last_prediction_time = None
        self.prediction_period = prediction_period
        self.last_h_pred = None
        self.last_u = 0.0

    def __call__(self, t, h, v, p):
        # no brakes during burn or descent
        if t < p.burn_time or v <= 0:
            self.last_t = t
            self.integral = 0.0
            return 0.0, 0.0

        # don't control until we're reasonably high and subsonic
        if h < self.activate_frac * self.target_ctrl or abs(v) > self.v_subsonic_max:
            self.last_t = t
            return 0.0, 0.0

        # --- decide if we should update the RK prediction ---
        if (self.last_prediction_time is None or
                (t - self.last_prediction_time) >= self.prediction_period):
            # for now, assume brakes don't change during prediction
            # (you could also pass current u estimate if you want)
            u_future = 0.0

            self.last_h_pred = predict_apogee_rk(
                h0=h,
                v0=v,
                t0=t,
                p=p,
                u_future=u_future,
                dt_predict=0.05,
                t_max_ahead=60.0,
            )
            self.last_prediction_time = t

        # if for some reason prediction hasn't been computed yet, fall back
        if self.last_h_pred is None:
            g = p.g
            h_pred = h + v**2 / (2 * g)
        else:
            h_pred = self.last_h_pred

        error = h_pred - self.target_ctrl


        if self.last_t is None:
            dt = 0.0
        else:
            dt = t - self.last_t
        self.last_t = t

        # candidate integral and control (for anti-windup)
        integral_candidate = self.integral + error * dt
        u_unsat = self.kp * error + self.ki * integral_candidate

        # clamp to overshoot-only and [0, 1]
        if u_unsat <= 0.0:
            u = 0.0
        elif u_unsat >= 1.0:
            u = 1.0
        else:
            u = u_unsat
            self.integral = integral_candidate  # only integrate when not saturated

        self.last_u = u
        return u, error



def make_pi_apogee_policy(target_apogee_m, kp, ki,  bias_m):
    controller = PIApogeeController(target_apogee_m, kp, ki, bias_m)

    def policy(t, h, v, p):
        return controller(t, h, v, p)

    return policy
